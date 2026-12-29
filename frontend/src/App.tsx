import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { Place } from "./address";
import { formatPlace, HOME, parsePlace } from "./address";
import { api, onFolderMoved, reloadHome } from "./api";
import { SimulatePage } from "./app/SimulatePage";
import type { Calibration } from "./app/shared";
import { AUTO_SIMULATE_KEY, BUSY, EDITOR_KEY, FIRST_RUN_KEY, loadAutoSimulate, loadEditor, loadRobotLog, loadRunOnSave, ON_SAVE_KEY, PAGE_IDS, PAGES, ROBOT_LOG_KEY, THEME_LABEL } from "./app/shared";
import { useAddress } from "./app/useAddress";
import { useEditors } from "./app/useEditors";
import { useKeys } from "./app/useKeys";
import { useRealLog } from "./app/useRealLog";
import { useRunForm } from "./app/useRunForm";
import { useSettings } from "./app/useSettings";
import { useRuns } from "./app/useRuns";
import { useWorkspace } from "./app/useWorkspace";
import type { CheckRequest } from "./autoncheck";
import { checkRequest } from "./autoncheck";
import { Stopped, useAppMenu } from "./components/AppMenu";
import { FirstRun, firstSteps } from "./components/FirstRun";
import { later } from "./components/later";
import { useRunFiles } from "./components/RunFiles";
import { RunsList } from "./components/RunsList";
import { Sidebar } from "./components/Sidebar";
import type { AppDialog } from "./desktop";
import type { Layers } from "./draw";
import { embedded, hostTheme, onHostTheme } from "./host";
import { NARROW, SHORT, useMedia, usePanel } from "./layout";
import type { AnalyzeTool, ScoreRequest } from "./pages/AnalyzePage";
import type { CalibrateTab } from "./pages/CalibratePage";
import { Playhead, usePlayheadClock } from "./playhead";
import type { Editor } from "./problems";
import type { ConvertedRoute, RunProblem, WorkspaceItem } from "./protocol";
import type { RunFileActions } from "./runfiles";
import type { RunForm } from "./runform";
import { NO_CPU } from "./cpu";
import { useRoving } from "./roving";
import { fileName, routineKey, splitKey, tabTitle } from "./tabkey";
import { emptyForm, following, formToRun, sameRun, specToForm, withCpu, withProgram } from "./runform";
import type { Theme } from "./theme";
import { applyTheme, loadTheme, nextTheme } from "./theme";

// The editors (and CodeMirror) load when a config is first opened, the pages when first shown, and
// the dialogs when they're first asked for (components/later.tsx)
const ConfigEditor = later("editor", () => import("./components/ConfigEditor").then((m) => m.ConfigEditor));
const RouteEditor = later("editor", () => import("./components/RouteEditor").then((m) => m.RouteEditor));
const SweepsPage = later("page", () => import("./pages/SweepsPage").then((m) => m.SweepsPage));
const BenchPage = later("page", () => import("./pages/BenchPage").then((m) => m.BenchPage));
const CalibratePage = later("page", () => import("./pages/CalibratePage").then((m) => m.CalibratePage));
const AnalyzePage = later("page", () => import("./pages/AnalyzePage").then((m) => m.AnalyzePage));
const BuildPage = later("page", () => import("./pages/BuildPage").then((m) => m.BuildPage));
const GuidePage = later("page", () => import("./pages/GuidePage").then((m) => m.GuidePage));
const AppDialogs = later("dialog", () => import("./components/AppDialogs").then((m) => m.AppDialogs));
const ExportDialog = later("dialog", () => import("./components/ExportDialog").then((m) => m.ExportDialog));
const KeysHelp = later("dialog", () => import("./components/KeysHelp").then((m) => m.KeysHelp));
const NewFieldDialog = later("dialog", () => import("./components/NewFieldDialog").then((m) => m.NewFieldDialog));
const NewRobotDialog = later("dialog", () => import("./components/NewRobotDialog").then((m) => m.NewRobotDialog));
const NewRouteDialog = later("dialog", () => import("./components/NewRouteDialog").then((m) => m.NewRouteDialog));
const NewScenarioDialog = later("dialog", () => import("./components/NewScenarioDialog").then((m) => m.NewScenarioDialog));

/** The app's shell: the header and its pages, the workspace list, and whichever page is on
 * show. What each feature keeps is in a file of its own in app/: the folder (useWorkspace), the
 * run form (useRunForm), the runs (useRuns), a real robot's log (useRealLog), the editors
 * (useEditors), the address (useAddress), the keys (useKeys); the Simulate page is
 * app/SimulatePage. What several of them share is here: the page, the form, a run's problem. */
export function App() {
  // where the address says to be (address.ts): the page and Calibrate's tab at once, the
  // editor and the run once the folder is listed
  const [arrival] = useState<Place>(() => parsePlace(location.hash) ?? HOME);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [form, setForm] = useState<RunForm>(emptyForm);
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const [layers, setLayers] = useState<Layers>({ trails: true, estimate: true, beams: true, forces: true, drawings: true });
  const [hiddenDrawings, setHiddenDrawings] = useState<string[]>([]); // layers of the robot code's drawings
  const [theme, setTheme] = useState<Theme>(() => hostTheme() ?? loadTheme());
  const [follow, setFollow] = useState(false);
  const [editor, setEditor] = useState<Editor>(loadEditor);
  const [help, setHelp] = useState(false);
  const [page, setPage] = useState<string>(arrival.page === "edit" ? "simulate" : arrival.page); // a PageId, or an open config's path
  const [visited, setVisited] = useState<string[]>(["simulate"]); // pages made so far (they stay)
  const [analyzeRobot, setAnalyzeRobot] = useState("");
  const [analyzeTool, setAnalyzeTool] = useState<AnalyzeTool>("motors");
  const [mclLogs, setMclLogs] = useState<string[]>([]); // ticked on Analyze, to score
  const [mclScore, setMclScore] = useState<ScoreRequest | null>(null); // a log bar's Statistics
  const [benchScenario, setBenchScenario] = useState("");
  const [calibration, setCalibration] = useState<Calibration>({
    robot: "",
    log: "",
    project: "",
    session: arrival.session ?? "",
    tab: arrival.tab ?? "session",
  });
  const [checkAsked, setCheckAsked] = useState<CheckRequest | null>(null); // a run's log, for the autonomous check
  const [buildProject, setBuildProject] = useState<string | null>(null);
  const [exportingProject, setExportingProject] = useState<string | null>(null); // its routes, in the Export dialog
  const [guide, setGuide] = useState<{ doc: string; at: string | null }>({ doc: arrival.doc ?? "", at: arrival.at ?? null }); // the Guide page's document and heading
  const [startHidden, setStartHidden] = useState(false); // "Start here" was put away, for this folder
  const [writingStarter, setWritingStarter] = useState(false);
  const [appDialog, setAppDialog] = useState<AppDialog | null>(null); // one of the app menu's
  const [stopped, setStopped] = useState(false); // vexsim was stopped from the page
  const [moved, setMoved] = useState<string | null>(null); // another folder was opened since this page loaded
  // the shell fits its window (layout.ts): what's folded away in a short or a narrow one
  const short = useMedia(SHORT);
  const narrow = useMedia(NARROW);
  const [sidebarOpen, setSidebarOpen] = usePanel("sidebar", narrow);
  const [readoutOpen, setReadoutOpen] = usePanel("readout", narrow);
  const [bottomOpen, setBottomOpen] = usePanel("bottom", short);
  const [runbarOpen, setRunbarOpen] = useState<boolean | null>(null); // by hand; null: as the window asks
  const [runOnSave, setRunOnSave] = useState(loadRunOnSave); // a save of the run's code runs it again
  const [robotLog, setRobotLog] = useState(loadRobotLog); // each run logs its robot's sensors, as vexsim's logger does
  const [autoSimulate, setAutoSimulate] = useState(loadAutoSimulate); // the maker simulates a route after each change
  // each of these is one stop for Tab, the arrow keys moving within it (roving.ts)
  const pageTabs = useRoving<HTMLDivElement>('[role="tab"]');
  const fileTabs = useRoving<HTMLDivElement>("button");
  const appTools = useRoving<HTMLDivElement>("button");
  const playhead = useMemo(() => new Playhead(), []);
  usePlayheadClock(playhead);
  useEffect(() => {
    if (PAGE_IDS.includes(page)) setVisited((pages) => (pages.includes(page) ? pages : [...pages, page]));
  }, [page]);

  // what each feature keeps (app/)
  const ws = useWorkspace(setForm);
  const { info, workspace, scan, configurations } = ws;
  const root = info?.workspace ?? "";
  const runForm = useRunForm({ form, setForm, ws, setProblem });
  const runs = useRuns({ root, playhead, form, setForm, setProblem, setPage, configurations, runOnSave, robotLog });
  const { store, busy, spec, source, recording, startRun, loadRuns, attach } = runs;
  const settings = useSettings({ ready: !!info, program: form.program, robot: form.robot, field: form.field, rescans: ws.rescans, store });
  const log = useRealLog({ runs, playhead, form, setForm, workspace, configurations, routines: runForm.routines, setProblem, setPage, setCalibration });
  const { realLog, openRealLog } = log;
  const showEditor = () => {
    if (narrow) setSidebarOpen(false); // the list it was opened from was over the page
  };
  const editors = useEditors({ ws, setForm, setPage, onOpen: showEditor });
  const { openConfig, openRoute, openConfigs, unsaved } = editors;
  // routes with changes not saved, in the maker: an export reads their files as last saved
  const unsavedRoutes = useMemo(() => editors.openRoutes.filter((path) => unsaved[path]), [editors.openRoutes, unsaved]);
  // every file with changes not saved (the browser asks before the page is left with them):
  // Open folder… waits for them, and Stop vexsim says they're lost
  const unsavedFiles = useMemo(() => Object.keys(unsaved).filter((path) => unsaved[path]), [unsaved]);
  const appMenu = useAppMenu({ info, unsaved: unsavedFiles, onDialog: setAppDialog, onStopped: () => setStopped(true) });
  const { setArrived, goRef, restoreRef } = useAddress({ page, setPage, calibration, setCalibration, guide, setGuide, workspace, configurations, setForm, runs, openConfig, openRoute });

  useEffect(() => {
    applyTheme(theme);
  }, [theme]);
  useEffect(() => onHostTheme(setTheme), []); // inside VS Code, its theme's colors
  useEffect(() => onFolderMoved(setMoved), []);

  useEffect(() => {
    try {
      localStorage.setItem(EDITOR_KEY, editor);
    } catch {
      // storage off: not remembered
    }
  }, [editor]);
  useEffect(() => {
    try {
      localStorage.setItem(ON_SAVE_KEY, runOnSave ? "on" : "off");
    } catch {
      // storage off: not remembered
    }
  }, [runOnSave]);
  useEffect(() => {
    try {
      localStorage.setItem(ROBOT_LOG_KEY, robotLog ? "on" : "off");
    } catch {
      // storage off: not remembered
    }
  }, [robotLog]);
  useEffect(() => {
    try {
      localStorage.setItem(AUTO_SIMULATE_KEY, autoSimulate ? "on" : "off");
    } catch {
      // storage off: not remembered
    }
  }, [autoSimulate]);

  const { setInfo } = ws;
  useEffect(() => {
    (async () => {
      try {
        const about = await api.info();
        setInfo(about);
        document.title = `vexsim · ${about.workspace_name}`;
        try {
          setStartHidden(localStorage.getItem(FIRST_RUN_KEY + about.workspace) === "hidden");
        } catch {
          // storage off: it shows until its steps are done
        }
        const found = await scan(about, true);
        loadRuns();
        const running = (await api.sessions())
          .filter((s) => s.state !== "stopped")
          .sort((a, b) => b.created - a.created)[0];
        if (running) attach(running.id, 1);
        // where the address says: its editor, or its run unless one is going (the field is its).
        // Unless it has moved on meanwhile (Back, pressed before the folder was listed).
        const going = !!running && BUSY.includes(running.state);
        if (formatPlace(parsePlace(location.hash) ?? HOME) === formatPlace(arrival)) {
          if (arrival.page === "edit") goRef.current(arrival, found?.items ?? []);
          else if (arrival.run && !going) await restoreRef.current(arrival.run, running?.run_id === arrival.run, false);
        }
      } catch (error) {
        setLoadError((error as Error).message);
      } finally {
        setArrived(true);
      }
    })();
  }, [arrival, attach, scan, loadRuns, setInfo, setArrived, goRef, restoreRef]);

  // in a short window the run bar is one line once a run is on show (Edit unfolds it)
  const onShow = source.kind !== "preview" || realLog !== null;
  const runbarFolded = !(runbarOpen ?? !(short && onShow));

  const run = useCallback(async () => {
    const result = formToRun(form);
    if ("error" in result) {
      setRunbarOpen(true); // what's wrong is in the bar
      setProblem({ error: result.error, issues: [] });
      return;
    }
    setRunbarOpen(null); // set up and run: the bar folds again where there's little room
    const chosen = configurations.find((c) => c.name === form.config);
    const name = chosen && sameRun(form, chosen) ? chosen.name : null; // as saved: its name
    await startRun(result.spec, name, result.length);
  }, [configurations, form, startRun]);

  /** A route (just saved in the maker) run on the Simulate page, with its timeline and plots. */
  const watchRoute = async (path: string) => {
    const next = (await runForm.routeForm(path))(form);
    setForm(next);
    runs.setShown(null);
    setPage("simulate");
    const result = formToRun(next); // (as long as the bar says, as Run would)
    if ("error" in result) setProblem({ error: result.error, issues: [] });
    else await startRun(result.spec, null, result.length);
  };

  /** An FBLib route written into its project as a routine: the run bar takes it, with the route's
   * robot, field and start (a routine names no robot or field), so it runs as the route did; and
   * it opens in the maker. (A robot or field the list doesn't have, inside the project say, can't
   * be picked: the bar keeps the one it has.) */
  const routeConverted = async (made: ConvertedRoute) => {
    const key = routineKey(made.path, made.routine);
    const set = await runForm.routeForm(key);
    const listed = (kind: WorkspaceItem["kind"], path: string | null | undefined) => !!workspace?.items.some((item) => item.kind === kind && item.path === path);
    setForm((current) => ({
      ...set(current),
      config: "",
      ...(listed("robot", made.robot) ? { robot: made.robot! } : {}),
      ...(!made.field || listed("field", made.field) ? { field: made.field ?? "" } : {}),
    }));
    await editors.routeCreated(key);
  };

  /** What a recorded run's files' menu does with a log its code wrote to its SD card: plays it
   * on the field, sets the run up to follow it (from where it starts), fits to it, checks its
   * routine; its rays, its fit and its check are the run's robot's, whichever the form has now. */
  const fileActions: RunFileActions = {
    play: (file, run) => {
      if (narrow) setSidebarOpen(false);
      return openRealLog(file.kind === "mcllog" ? "mcllog" : "robotlog", file.path, false, run.spec.robot);
    },
    follow: async (file, run) => {
      const found = file.kind === "mcllog" ? await api.mclLog(file.path) : await api.robotLog(file.path, run.spec.robot);
      if ("problem" in found) throw new Error(found.problem.error);
      if ("why" in found.ok) throw new Error(found.ok.why);
      const start = found.ok.summary.start;
      setForm((f) => following(f, file.path, start));
      setProblem(null);
      if (narrow) setSidebarOpen(false);
      setPage("simulate");
    },
    fit: (file, run) => {
      setCalibration((c) => ({ ...c, robot: run.spec.robot, log: file.path, tab: "quick" }));
      if (narrow) setSidebarOpen(false);
      setPage("calibrate");
    },
    check: (file, run) => {
      setCalibration((c) => ({ ...c, robot: run.spec.robot, tab: "check" }));
      setCheckAsked((asked) => checkRequest(run, file, (asked?.id ?? 0) + 1));
      if (narrow) setSidebarOpen(false);
      setPage("calibrate");
    },
    charge: (file, run) => {
      setForm(withCpu(specToForm(run.spec), { ...NO_CPU, mode: "charge", costs: file.path }));
      setProblem(null);
      if (narrow) setSidebarOpen(false);
      setPage("simulate");
    },
  };
  const runFiles = useRunFiles(fileActions);

  /** An MCL log's numbers (the log bar's Statistics): scored at once on the Analyze page. */
  const mclStatistics = useCallback((path: string) => {
    setMclLogs([path]);
    setAnalyzeTool("mcl");
    setMclScore((asked) => ({ logs: [path], id: (asked?.id ?? 0) + 1 }));
    setPage("analyze");
  }, []);

  // (byDefault: what the page starts with. It's said just after its list shows, and a pick made in
  // between stays)
  const pickCalibrationRobot = useCallback((robot: string, byDefault = false) => setCalibration((c) => ({ ...c, robot: (byDefault && c.robot) || robot })), []);
  const pickCalibrationLog = useCallback((log: string, byDefault = false) => setCalibration((c) => ({ ...c, log: (byDefault && c.log) || log })), []);
  const pickCalibrationProject = useCallback((project: string, byDefault = false) => setCalibration((c) => ({ ...c, project: (byDefault && c.project) || project })), []);
  const pickCalibrationSession = useCallback((session: string) => setCalibration((c) => ({ ...c, session })), []);
  const pickCalibrationTab = useCallback((tab: CalibrateTab) => setCalibration((c) => ({ ...c, tab })), []);

  /** A workspace item clicked in the sidebar: for the page on show where it's of use there,
   * else for a run on the Simulate page. */
  const pick = (item: WorkspaceItem) => {
    if (narrow) setSidebarOpen(false); // the list was over the page: show what was picked
    if (item.kind === "invalid") {
      openConfig(item.path); // to fix it
      return;
    }
    if (item.kind === "scenario") {
      setBenchScenario(item.path);
      setPage("bench");
      return;
    }
    if (item.kind === "calsession") {
      setCalibration((c) => ({ ...c, session: item.path, tab: "session" }));
      setPage("calibrate");
      return;
    }
    if (item.kind === "mcllog" && page === "analyze") {
      setAnalyzeTool("mcl"); // ticked (or not) on the MCL logs tool
      setMclLogs((logs) => (logs.includes(item.path) ? logs.filter((p) => p !== item.path) : [...logs, item.path]));
      return;
    }
    if (item.kind === "mcllog") {
      setPage("simulate");
      void openRealLog("mcllog", item.path);
      return;
    }
    if (item.kind === "robotlog") {
      // a calibration test's log is a session's; any other with nothing to play is for the quick fit
      void openRealLog("robotlog", item.path, !item.detail.startsWith("calibration log"));
      return;
    }
    if (item.kind === "route") {
      setPage("simulate");
      void runForm.pickRoute(item.routine ? routineKey(item.path, item.routine) : item.path);
      return;
    }
    if (page === "analyze" && item.kind === "robot") return setAnalyzeRobot(item.path);
    if (page === "calibrate" && item.kind === "robot") return setCalibration((c) => ({ ...c, robot: item.path }));
    if (page === "calibrate" && item.kind === "project") return setCalibration((c) => ({ ...c, project: item.path }));
    if (page === "build" && item.kind === "project") return setBuildProject(item.path);
    setPage("simulate");
    if (item.kind === "log") {
      runs.openTelemetryLog(item.path);
      return;
    }
    if (item.kind === "program" || item.kind === "project") return setForm(withProgram(form, item.path, item.kind === "project"));
    if (item.kind === "cpucosts") return setForm(withCpu(form, { ...NO_CPU, mode: "charge", costs: item.path }));
    if (item.kind === "robot" || item.kind === "field" || item.kind === "input") setForm({ ...form, [item.kind]: item.path });
  };
  // what the page on show has picked from the sidebar, to mark there
  const picked: string[] | null =
    page === "analyze"
      ? [analyzeRobot, ...mclLogs]
      : page === "bench"
        ? [benchScenario]
        : page === "calibrate"
          ? [calibration.robot, calibration.log, calibration.project, calibration.session]
          : page === "build"
            ? [buildProject ?? ""]
            : null;

  // --- a way in (phase 15.4): the guide, and a first run's steps ------------------------------

  /** A document of the guide (and a heading of it), on the Guide page. */
  const openGuide = useCallback((doc: string, at: string | null = null) => {
    setGuide({ doc, at });
    setPage("guide");
  }, []);
  /** A link to a place in the guide: its address (to open in another tab), and going there. */
  const guideLink = useCallback(
    (doc: string, at: string | null = null) => ({ href: formatPlace({ page: "guide", doc, ...(at ? { at } : {}) }), go: () => openGuide(doc, at) }),
    [openGuide],
  );
  const hideStart = () => {
    setStartHidden(true);
    try {
      if (info) localStorage.setItem(FIRST_RUN_KEY + info.workspace, "hidden");
    } catch {
      // storage off: put away until the page is opened again
    }
  };
  /** Run what the form names, but for `change`: the first run's steps. */
  const runWith = async (change: Partial<RunForm>) => {
    const next: RunForm = { ...form, config: "", routine: "", route: "", input: "", follow: "", following: false, cpu: NO_CPU, ...change };
    setForm(next);
    const result = formToRun(next);
    if ("error" in result) setProblem({ error: result.error, issues: [] });
    else await startRun(result.spec, null, result.length);
  };
  /** The starter program, written into the folder, shown in the list and picked. */
  const addStarter = async () => {
    setWritingStarter(true);
    try {
      const made = await api.starterProgram();
      if (info) await scan(info, false);
      editors.showMade(made.path, "program");
      setForm((current) => ({ ...withProgram(current, made.path, false), config: "", mode: "" }));
      setProblem(null);
    } catch (error) {
      setProblem({ error: `Couldn't add a starter program: ${(error as Error).message}`, issues: [] });
    } finally {
      setWritingStarter(false);
    }
  };
  const items = workspace?.items ?? [];
  const first = firstSteps(items, runs.runs, store ? (spec ?? {}) : null);
  // "Start here" shows in a folder that's new to vexsim, while no run is going, until it's put away
  const startShown = !!workspace && runs.runsLoaded && !startHidden && !busy && !realLog && !(first.robot && first.driven && first.program && first.ran);

  useKeys({
    help,
    setHelp,
    narrow,
    sidebarOpen,
    setSidebarOpen,
    page,
    speed: runs.speed,
    changeSpeed: runs.changeSpeed,
    store,
    state: runs.state,
    scrubbing: recording !== null || log.logAlone,
    driving: runs.driving,
    playhead,
    restart: runs.restart,
    setLayers,
  });

  /** To the Run button, past everything before it (the skip link's): or, with no robot to
   * run yet, to the first thing to set. */
  const skipToRun = (event: { preventDefault: () => void }) => {
    event.preventDefault(); // not a place in the address
    setPage("simulate");
    requestAnimationFrame(() => {
      const run = document.getElementById("run") as HTMLButtonElement | null;
      (run && !run.disabled ? run : document.querySelector<HTMLElement>(".runbar select, .runbar button:not(:disabled)"))?.focus();
    });
  };

  // the tab of the page on show in view: with files open, the tabs can be wider than their room
  const tabs = useRef<HTMLDivElement>(null);
  useEffect(() => {
    // (not scrollIntoView: Tab would go on from there, past the link to Run)
    const room = tabs.current;
    const at = room?.querySelector(".pagetab.on")?.getBoundingClientRect();
    if (!room || !at) return;
    const { left, right } = room.getBoundingClientRect();
    if (at.right > right) room.scrollLeft += at.right - right;
    else if (at.left < left) room.scrollLeft -= left - at.left;
  }, [page, openConfigs.length]);

  if (stopped) return <Stopped />;
  return (
    <div className="app">
      <a className="skip" href="#run" onClick={skipToRun} data-testid="skip-to-run">
        Skip to Run
      </a>
      <header className="topbar">
        <button
          type="button"
          className={`ghost small sidebar-toggle${sidebarOpen ? " on" : ""}`}
          aria-expanded={sidebarOpen}
          aria-controls="sidebar"
          onClick={() => setSidebarOpen(!sidebarOpen)}
          title={sidebarOpen ? "Fold the workspace list away" : "The workspace list: robots, fields, programs, logs, and the runs"}
          aria-label="Workspace list"
          data-testid="sidebar-toggle"
        >
          <span aria-hidden="true">☰</span>
        </button>
        <span className="wordmark">vexsim</span>
        <div className="pagetabs" ref={tabs}>
          <div className="pagetabs-pages" role="tablist" aria-label="Pages" {...pageTabs.props}>
            {PAGES.map(([id, label, hint]) => (
              <button key={id} role="tab" aria-selected={page === id} className={`pagetab${page === id ? " on" : ""}`} onClick={() => setPage(id)} title={hint} data-testid={`page-${id}`}>
                {label}
              </button>
            ))}
          </div>
          {openConfigs.length > 0 && <span className="pagetabs-gap" aria-hidden="true" />}
          {openConfigs.length > 0 && (
            // the files open in editors: each a button to its editor, and one to close it
            <div className="pagetabs-files" role="toolbar" aria-label="Open files" {...fileTabs.props}>
              {openConfigs.map((path) => (
                <span key={path} className={`pagetab config${page === path ? " on" : ""}`}>
                  <button type="button" aria-current={page === path ? "page" : undefined} onClick={() => setPage(path)} title={tabTitle(path)} data-testid={`page-${path}`}>
                    {splitKey(path).routine ?? fileName(path)}
                    {unsaved[path] && (
                      <span className="unsaved" title="Unsaved changes" aria-label="unsaved changes">
                        {" "}
                        ●
                      </span>
                    )}
                  </button>
                  <button type="button" className="close" onClick={() => editors.askToClose(path)} aria-label={`Close ${path}`} title="Close">
                    ×
                  </button>
                </span>
              ))}
            </div>
          )}
        </div>
        {info && <span className="muted small version">v{info.version}</span>}
        <div className="topbar-tools" role="toolbar" aria-label="The app" {...appTools.props}>
          <button className="ghost small" onClick={() => setHelp(true)} title="Every key, for running and driving (?)" data-testid="keys">
            Keys
          </button>
          <button className="ghost small" onClick={() => setTheme(nextTheme(theme))} title="Light, dark, or as your system is set">
            {THEME_LABEL[theme]}
          </button>
          {appMenu.button}
        </div>
      </header>
      {moved ? (
        <div className="banner" role="alert" data-testid="folder-moved">
          <span aria-hidden="true">⚠</span> vexsim has opened another folder since this page was loaded: {moved}. What this page shows is the last folder's.{" "}
          <button type="button" className="small" onClick={reloadHome}>
            Load it
          </button>
        </div>
      ) : (
        loadError && (
          <div className="banner" role="alert">
            <span aria-hidden="true">⚠</span> Can't reach vexsim: {loadError}. Is <code>vexsim ui</code> still running? Open the link it printed.
          </div>
        )
      )}
      <div className={`workarea${sidebarOpen ? "" : " no-sidebar"}`}>
        {sidebarOpen && narrow && <div className="scrim" onClick={() => setSidebarOpen(false)} aria-hidden="true" />}
        <Sidebar
          hidden={!sidebarOpen}
          workspace={workspace}
          form={form}
          page={page}
          picked={picked}
          onPick={pick}
          onEdit={(item) => (item.kind === "route" ? openRoute(item.routine ? routineKey(item.path, item.routine) : item.path) : openConfig(item.path))}
          onExportRoutes={(item) => setExportingProject(item.path)}
          onDuplicate={editors.duplicateItem}
          onDelete={editors.deleteItem}
          made={editors.made}
          unsaved={unsaved}
          editor={editor}
          onNewRobot={() => editors.setNewRobot(true)}
          onNewRoute={() => editors.setNewRoute(true)}
          onNewField={() => editors.setNewField(true)}
          onNewScenario={() => editors.setNewScenario(true)}
          loading={ws.scanning}
          onRefresh={() => info && scan(info, false, "fresh").catch(() => {})} // (the list stays as it was)
          shownLog={recording?.key.startsWith("log:") ? recording.key.slice(4) : null}
          realLog={realLog?.tape.path ?? null}
          runCount={runs.runs.length}
          onRunsTab={loadRuns}
          runs={
            <RunsList
              runs={runs.runs}
              shown={recording?.run?.id ?? null}
              compared={runs.compared.map((r) => r.key)}
              opening={runs.opening}
              canCompare={source.kind !== "preview"}
              onOpen={runs.openRecorded}
              onCompare={runs.toggleCompare}
              onKeep={(record, kept) => runs.changeRun(record, { kept })}
              onRename={(record, name) => runs.changeRun(record, { name })}
              onDelete={runs.deleteRun}
              files={runFiles}
            />
          }
        />
        <main className="main">
          <SimulatePage
            hidden={page !== "simulate"}
            ws={ws}
            runs={runs}
            log={log}
            form={form}
            onForm={setForm}
            runForm={runForm}
            settings={settings}
            onRun={run}
            onNewRobot={() => editors.setNewRobot(true)}
            onNewField={() => editors.setNewField(true)}
            onStatistics={mclStatistics}
            runbarFolded={runbarFolded}
            onRunbarFold={short && onShow ? (folded) => setRunbarOpen(!folded) : undefined}
            runOnSave={runOnSave}
            onRunOnSave={setRunOnSave}
            robotLog={robotLog}
            onRobotLog={setRobotLog}
            firstRun={
              startShown && (
                <FirstRun
                  done={first}
                  busy={runs.starting || writingStarter}
                  onNewRobot={() => editors.setNewRobot(true)}
                  onDrive={() => runWith({ program: "", mode: "" })}
                  onStarter={addStarter}
                  onRunProgram={() => runWith({ program: items.find((i) => i.path === form.program && i.kind !== "robot")?.path ?? items.find((i) => i.kind === "program")?.path ?? "", mode: "" })}
                  guide={guideLink("readme")}
                  onHide={hideStart}
                  onOpenFolder={embedded ? undefined : () => setAppDialog("folders")}
                />
              )
            }
            playhead={playhead}
            layers={layers}
            onLayers={setLayers}
            hiddenDrawings={hiddenDrawings}
            onHiddenDrawings={setHiddenDrawings}
            follow={follow}
            onFollow={setFollow}
            readoutOpen={readoutOpen}
            onReadoutOpen={setReadoutOpen}
            bottomOpen={bottomOpen}
            onBottomOpen={setBottomOpen}
            problem={problem}
            root={root}
            editor={editor}
            onEditor={setEditor}
            runFiles={runFiles}
          />
          <>
            {/* the maker's page has its headings here: its bar is its file's name, its parts are h3s */}
            {editors.openRoutes.includes(page) && <h1 className="visually-hidden">{tabTitle(page)}</h1>}
            {editors.openRoutes.includes(page) && <h2 className="visually-hidden">The autonomous maker</h2>}
            {openConfigs.map((path) =>
              editors.openRoutes.includes(path) ? (
                <RouteEditor
                  key={editors.editorKey(path)}
                  path={path}
                  run={{ robot: form.robot, field: form.field, start: runForm.startPose ? [runForm.startPose[0], runForm.startPose[1], runForm.startPose[2]] : null }}
                  active={page === path}
                  closing={editors.closing === path}
                  workspace={workspace}
                  onClose={() => editors.closeConfig(path)}
                  onKeepOpen={() => editors.setClosing(null)}
                  onDirty={editors.markUnsaved}
                  onRenamed={editors.renameRoute}
                  onRoutineSaved={(file, was, now) => {
                    runForm.routineSaved(file, was, now);
                    ws.readSweeps();
                  }}
                  savedRuns={configurations}
                  savedSweeps={ws.sweeps}
                  onRenameInSaved={ws.renameInSaved}
                  onSaved={() => info && scan(info, false)}
                  onWatch={watchRoute}
                  onOpen={editors.routeCreated}
                  onConverted={routeConverted}
                  unsavedRoutes={unsavedRoutes}
                  autoSimulate={autoSimulate}
                  onAutoSimulate={setAutoSimulate}
                  request={editors.driveRequests[path] ?? null}
                />
              ) : (
                <ConfigEditor
                  key={path}
                  path={path}
                  active={page === path}
                  closing={editors.closing === path}
                  onClose={() => editors.closeConfig(path)}
                  onKeepOpen={() => editors.setClosing(null)}
                  onDirty={editors.markUnsaved}
                  onSaved={() => info && scan(info, false)}
                  request={editors.overrideRequests[path] ?? null}
                  design={editors.designing.includes(path)}
                  workspace={workspace}
                />
              ),
            )}
          </>
          <>
            {visited.includes("sweeps") && (
              <div className="pagebox" hidden={page !== "sweeps"}>
                <SweepsPage workspace={workspace} configurations={configurations} written={ws.sweepsWritten} onSaved={ws.setSweeps} onWatch={runs.watchTrial} runs={runs.runs} />
              </div>
            )}
            {visited.includes("bench") && (
              <div className="pagebox" hidden={page !== "bench"}>
                <BenchPage workspace={workspace} scenario={benchScenario} rescans={ws.rescans} onScenario={setBenchScenario} onWorstCase={runs.watchWorstCase} runs={runs.runs} />
              </div>
            )}
            {visited.includes("calibrate") && (
              <div className="pagebox" hidden={page !== "calibrate"}>
                <CalibratePage
                  workspace={workspace}
                  robot={calibration.robot}
                  onRobot={pickCalibrationRobot}
                  log={calibration.log}
                  onLog={pickCalibrationLog}
                  project={calibration.project}
                  onProject={pickCalibrationProject}
                  session={calibration.session}
                  onSession={pickCalibrationSession}
                  tab={calibration.tab}
                  onTab={pickCalibrationTab}
                  check={checkAsked}
                  onApply={editors.applyOverrides}
                  onApplySession={editors.applySession}
                  onDriveToRoute={editors.applyDrive}
                  onEdit={openConfig}
                  onPlayLog={log.playLog}
                  onRescan={() => info && scan(info, false)}
                  runs={runs.runs}
                  guide={guideLink}
                />
              </div>
            )}
            {visited.includes("analyze") && (
              <div className="pagebox" hidden={page !== "analyze"}>
                <AnalyzePage
                  workspace={workspace}
                  robot={analyzeRobot || form.robot}
                  onRobot={setAnalyzeRobot}
                  active={page === "analyze"}
                  tool={analyzeTool}
                  onTool={setAnalyzeTool}
                  mclLogs={mclLogs}
                  onMclLogs={setMclLogs}
                  score={mclScore}
                  runs={runs.runs}
                />
              </div>
            )}
            {visited.includes("build") && (
              <div className="pagebox" hidden={page !== "build"}>
                <BuildPage
                  workspace={workspace}
                  root={root}
                  editor={editor}
                  project={buildProject}
                  onProject={setBuildProject}
                  rescans={ws.rescans}
                  unsavedRoutes={unsavedRoutes}
                  onExported={() => info && scan(info, false)}
                />
              </div>
            )}
            {visited.includes("guide") && (
              <div className="pagebox guidebox" hidden={page !== "guide"}>
                <GuidePage doc={guide.doc} at={guide.at} onGo={openGuide} />
              </div>
            )}
          </>
        </main>
      </div>
      {runFiles.menu}
      {appMenu.menu}
      {appDialog && (
        <AppDialogs
          which={appDialog}
          info={info}
          unsaved={unsavedFiles}
          onClose={() => setAppDialog(null)}
          onToolchain={() => {
            setAppDialog(null);
            setPage("build");
          }}
        />
      )}
      {help && <KeysHelp onClose={() => setHelp(false)} />}
      {editors.newRoute && (
        <NewRouteDialog
          projects={workspace?.items.filter((item) => item.kind === "project") ?? []}
          robots={workspace?.items.filter((item) => item.kind === "robot") ?? []}
          fields={workspace?.items.filter((item) => item.kind === "field") ?? []}
          project={form.program}
          robot={form.robot}
          field={form.field}
          start={runForm.startPose}
          taken={workspace?.items.map((item) => item.path) ?? []}
          onCreated={editors.routeCreated}
          onClose={() => editors.setNewRoute(false)}
        />
      )}
      {editors.newScenario && (
        <NewScenarioDialog
          scenarios={workspace?.items.filter((item) => item.kind === "scenario") ?? []}
          robots={workspace?.items.filter((item) => item.kind === "robot") ?? []}
          fields={workspace?.items.filter((item) => item.kind === "field") ?? []}
          robot={form.robot}
          field={form.field}
          taken={workspace?.items.map((item) => item.path) ?? []}
          onCreated={(path) => {
            setBenchScenario(path); // the one the Bench page runs, once it's ready
            void editors.scenarioCreated(path);
          }}
          onClose={() => editors.setNewScenario(false)}
        />
      )}
      {editors.newRobot && (
        <NewRobotDialog
          robots={workspace?.items.filter((item) => item.kind === "robot") ?? []}
          taken={workspace?.items.map((item) => item.path) ?? []}
          onCreated={editors.robotCreated}
          onClose={() => editors.setNewRobot(false)}
        />
      )}
      {editors.newField && (
        <NewFieldDialog
          fields={workspace?.items.filter((item) => item.kind === "field") ?? []}
          taken={workspace?.items.map((item) => item.path) ?? []}
          onCreated={editors.fieldCreated}
          onClose={() => editors.setNewField(false)}
        />
      )}
      {exportingProject && <ExportDialog project={exportingProject} unsaved={unsavedRoutes} onClose={() => setExportingProject(null)} onExported={() => info && scan(info, false)} />}
    </div>
  );
}
