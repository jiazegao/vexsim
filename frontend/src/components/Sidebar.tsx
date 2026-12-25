import type { ReactNode } from "react";
import { useCallback, useEffect, useId, useRef, useState } from "react";
import { useRoving } from "../roving";
import { embedded, HOSTS, openInHost } from "../host";
import type { ItemKind, WorkspaceInfo, WorkspaceItem } from "../protocol";
import type { Editor } from "../problems";
import { absolute, EDITORS, editorUrl } from "../problems";
import { routineKey } from "../tabkey";
import { exportsRoutes } from "../routines";
import type { RunForm } from "../runform";
import { useFolded } from "../sidebar";
import type { MenuAction } from "./ItemMenu";
import { ItemMenu } from "./ItemMenu";

const GROUPS: { kinds: ItemKind[]; title: string; hint: string }[] = [
  { kinds: ["robot"], title: "Robots", hint: "Click to run this robot" },
  { kinds: ["field"], title: "Fields", hint: "Click to run on this field" },
  { kinds: ["program"], title: "Python programs", hint: "Click to run this program" },
  { kinds: ["project"], title: "PROS projects", hint: "Click to build and run this project" },
  { kinds: ["route"], title: "Autonomous routes", hint: "Click to run this route in its project's autonomous()" },
  { kinds: ["input"], title: "Controller inputs", hint: "Click to drive with this recorded input" },
  { kinds: ["log"], title: "Telemetry logs", hint: "Click to play this log back, drawn with the robot and field picked above" },
  { kinds: ["calsession"], title: "Calibration sessions", hint: "Click to open this session on the Calibrate page" },
  { kinds: ["robotlog"], title: "Robot logs", hint: "Click to play this real robot's log on the field, beside the simulator (a log with no path to play opens on the Calibrate page, to fit)" },
  { kinds: ["mcllog"], title: "MCL logs", hint: "Click to play this real robot's log on the field, beside the simulator" },
  { kinds: ["cpucosts"], title: "Brain CPU costs", hint: "Click to charge the run with them: its code takes the time a run of it was measured at" },
  { kinds: ["scenario"], title: "Benchmark scenarios", hint: "Click to benchmark it" },
  { kinds: ["invalid"], title: "Unreadable configs", hint: "Click to open it and fix the YAML" },
];
// each group's name, for its fold (sidebar.ts): the first kind of item it lists
const NAMES = GROUPS.map((group) => group.kinds[0]);
const groupOf = (kind: ItemKind): ItemKind | undefined => GROUPS.find((group) => group.kinds.includes(kind))?.kinds[0];

/** An item made outside the list (New…, a mirrored route, the starter program), for the list to
 * show as it shows a copy: numbered, so each is heard once. */
export interface MadeItem {
  item: string; // its path, or an FBLib routine's key
  kind: ItemKind;
  id: number;
}

// What a click does on pages that take the item themselves
const PAGE_HINTS: Record<string, Partial<Record<ItemKind, string>>> = {
  analyze: { robot: "Click to analyze this robot", mcllog: "Click to tick this log to score on the MCL logs tool (again: to leave it out)" },
  calibrate: { robot: "Click to calibrate this robot", project: "Click to add the calibration routine to this project" },
  build: { project: "Click to pick this project" },
};

function inUse(item: WorkspaceItem, form: RunForm, shownLog: string | null, realLog: string | null): boolean {
  switch (item.kind) {
    case "robot":
      return form.robot === item.path;
    case "field":
      return form.field === item.path;
    case "program":
    case "project":
      return form.program === item.path;
    case "route":
      return item.routine ? false : form.route === item.path; // (a routine: picked as the program's routine)
    case "input":
      return form.input === item.path;
    case "cpucosts":
      return form.cpu.mode === "charge" && form.cpu.costs === item.path;
    case "log":
      return shownLog === item.path;
    case "mcllog":
    case "robotlog":
      return realLog === item.path;
    default:
      return false;
  }
}

type Tab = "workspace" | "runs";

/** What names an item here: its path, or an FBLib routine's key (its file and its name). */
const idOf = (item: WorkspaceItem) => (item.routine ? routineKey(item.path, item.routine) : item.path);

const CONFIGS: readonly ItemKind[] = ["robot", "field", "scenario", "invalid", "route"]; // edited in the app

/** What an item's menu offers: Edit (a config or a scenario in its editor here, a route in the
 * autonomous maker, any other file in your editor), a project's Export routes… (where it has
 * routes), Duplicate and Delete (files, not a project's folder). */
function itemActions(item: WorkspaceItem, root: string, editor: Editor, unsaved: boolean, routes: boolean, act: {
  edit: () => void;
  exportRoutes: () => void;
  duplicate: () => Promise<void>;
  remove: () => Promise<void>;
}): MenuAction[] {
  const folder = item.kind === "project" ? "A PROS project is a folder: copy or delete it with your file manager" : null;
  let edit: MenuAction;
  if (item.kind === "route") {
    edit = { label: "Edit", testid: `edit-${idOf(item)}`, title: "Open it in the autonomous maker: its steps beside its field, each step's end drawn", run: act.edit };
  } else if (item.kind === "scenario") {
    edit = { label: "Edit", testid: `edit-${item.path}`, title: "Open it in its editor: its YAML, checked as you type", run: act.edit };
  } else if (CONFIGS.includes(item.kind)) {
    edit = { label: "Edit", testid: `edit-${item.path}`, title: "Open it in its editor: its YAML beside a diagram you can drag", run: act.edit };
  } else {
    // a project opens at its src/main.cpp
    const file = absolute(root, item.kind === "project" ? `${item.path}/src/main.cpp` : item.path);
    if (embedded) {
      edit = { label: `Edit in ${HOSTS[embedded] ?? embedded}`, testid: `edit-${item.path}`, run: () => openInHost(file, 1, null) };
    } else {
      const href = editorUrl(editor, root, { file, line: 1, column: null });
      edit = href
        ? { label: `Edit in ${EDITORS[editor]}`, testid: `edit-${item.path}`, href }
        : { label: "Edit", testid: `edit-${item.path}`, disabled: "Pick an editor under “Open files in”, below the field, to edit it from here" };
    }
  }
  const exporting: MenuAction[] =
    item.kind === "project"
      ? [
          {
            label: "Export routes…",
            testid: `export-routes-${item.path}`,
            title: "Write its routes (routes/) into it as routines, for the robot: see what changes before it's written",
            run: act.exportRoutes,
            disabled: routes ? null : "It has no routes (routes/) to export",
          },
        ]
      : [];
  return [
    edit,
    ...exporting,
    { label: "Duplicate", testid: `duplicate-${idOf(item)}`, title: item.routine ? "A copy after it, in its file" : "A copy beside it", run: act.duplicate, disabled: folder },
    {
      label: "Delete",
      testid: `delete-${idOf(item)}`,
      run: act.remove,
      disabled: folder,
      confirm: `Delete ${item.routine ? `the routine ${item.routine} from ${item.path}` : item.path}?${unsaved ? " Its unsaved changes go too." : ""} It can't be undone.`,
    },
  ];
}

/** The workspace's files, to pick from, and the recorded runs. */
export function Sidebar(props: {
  workspace: WorkspaceInfo | null;
  form: RunForm;
  page: string; // the page on show: some take what's clicked themselves
  picked: string[] | null; // what that page has picked (null: the run form's picks show)
  onPick: (item: WorkspaceItem) => void;
  onEdit: (item: WorkspaceItem) => void; // open a robot or field config or a scenario in its editor, a route in the maker
  onExportRoutes: (item: WorkspaceItem) => void; // a project's routes, written into it as routines
  onDuplicate: (item: WorkspaceItem) => Promise<string>; // a copy beside it: its path
  onDelete: (item: WorkspaceItem) => Promise<void>;
  made: MadeItem | null; // the item made last outside the list: shown, its group opened
  unsaved: Record<string, boolean>; // configs with changes not saved, in their editors
  editor: Editor; // where files that aren't configs are edited
  onNewRobot: () => void;
  onNewRoute: () => void;
  onNewField: () => void;
  onNewScenario: () => void;
  onRefresh: () => void;
  loading: boolean;
  hidden?: boolean; // folded away (the page keeps what it has loaded)
  shownLog: string | null; // the telemetry log being played back
  realLog: string | null; // the real robot's log open beside the simulator (MCL or vexsim's)
  runs: ReactNode; // the Runs tab
  runCount: number;
  onRunsTab: () => void; // the Runs tab was opened: time to look for new runs
}) {
  const { workspace, form, onPick } = props;
  const projects = !!workspace?.items.some((item) => item.kind === "project");
  const robots = !!workspace?.items.some((item) => item.kind === "robot");
  /** Whether a project has routes (routes/) to export. */
  const routed = (item: WorkspaceItem) => !!workspace && exportsRoutes(item, workspace.items);
  const [tab, setTab] = useState<Tab>("workspace");
  const [menu, setMenu] = useState<{ item: WorkspaceItem; at: { x: number; y: number }; id: number } | null>(null);
  const [fresh, setFresh] = useState<string | null>(null); // just made: shown, and lit up a moment
  const [folded, fold] = useFolded(NAMES); // the groups folded away to their headings
  const lists = useId(); // each group's list, named for its heading's button
  const opened = useRef(0);
  // a menu closes itself, not one opened since (its action still going when another opened)
  const closeMenu = useCallback((id: number) => setMenu((open) => (open?.id === id ? null : open)), []);
  // The head (its tabs and Refresh) and the list are each one stop for Tab (roving.ts). In the
  // list Up and Down move between the groups' headings (Enter folds one), their New… buttons
  // and the items, Right reaches an item's ⋯ button (and a run's actions), and the Menu key (or
  // Shift+F10) opens an item's menu where it is.
  const head = useRoving<HTMLDivElement>("button");
  const items = useRoving<HTMLDivElement>("button.item, button.group-fold, button.group-action", { down: true, row: "li", beside: "button.item-more" });
  const runsList = useRoving<HTMLDivElement>("button.item", { down: true, row: "li", beside: ".run-actions button" });
  const list = items.group;
  useEffect(() => {
    if (!fresh) return;
    list.current?.querySelector(`[data-testid="item-${CSS.escape(fresh)}"]`)?.scrollIntoView({ block: "nearest" });
    const timer = setTimeout(() => setFresh(null), 2500);
    return () => clearTimeout(timer);
  }, [fresh, workspace]);
  /** An item just made, a copy or one made outside the list: its group opens if it was folded
   * away, in the render that lights the item up, so the list (above) can scroll to it. */
  const show = useCallback(
    (item: string, kind: ItemKind) => {
      const group = groupOf(kind);
      if (group) fold(group, false);
      setFresh(item);
    },
    [fold],
  );
  // one made outside the list (New…, a mirrored route, the starter program), each heard once
  const { made } = props;
  const heard = useRef(0);
  useEffect(() => {
    if (!made || made.id === heard.current) return;
    heard.current = made.id;
    show(made.item, made.kind);
  }, [made, show]);
  /** The menu, at the pointer (a right-click) or, from the keyboard or its ⋯ button, below
   * the item. */
  const openMenu = (item: WorkspaceItem, event: React.MouseEvent) => {
    event.preventDefault();
    const box = (event.currentTarget as HTMLElement).getBoundingClientRect();
    const pointer = event.type === "contextmenu" && (event.clientX || event.clientY);
    const at = pointer ? { x: event.clientX, y: event.clientY } : { x: box.left, y: box.bottom };
    setMenu((open) => (event.type === "click" && open && idOf(open.item) === idOf(item) ? null : { item, at, id: ++opened.current }));
  };
  const choose = (next: Tab) => {
    setTab(next);
    if (next === "runs") props.onRunsTab();
  };
  return (
    <nav className="sidebar" id="sidebar" aria-label="Workspace and runs" data-testid="workspace" hidden={props.hidden}>
      <div className="sidebar-head" role="toolbar" aria-label="The list" {...head.props}>
        <div className="sidebar-tabs" role="tablist" aria-label="What's listed">
          <button role="tab" aria-selected={tab === "workspace"} className={tab === "workspace" ? "on" : ""} onClick={() => choose("workspace")} data-testid="tab-workspace">
            Workspace
          </button>
          <button role="tab" aria-selected={tab === "runs"} className={tab === "runs" ? "on" : ""} onClick={() => choose("runs")} data-testid="tab-runs">
            Runs {props.runCount > 0 && <span className="count">{props.runCount}</span>}
          </button>
        </div>
        <span className="spacer" />
        {tab === "workspace" && (
          <button className="ghost small" onClick={props.onRefresh} disabled={props.loading} title="Look for new and changed files" data-testid="refresh">
            {props.loading ? "Scanning…" : "Refresh"}
          </button>
        )}
      </div>
      {tab === "runs" ? (
        <div {...runsList.props}>{props.runs}</div>
      ) : (
        <div {...items.props}>
          {workspace && workspace.items.length === 0 && (
            <p className="muted pad">No robot configs, programs or PROS projects in this folder yet.</p>
          )}
          {GROUPS.map((group) => {
            const items = workspace?.items.filter((item) => group.kinds.includes(item.kind)) ?? [];
            const newRobot = group.kinds[0] === "robot" && !!workspace; // a robot can be made in any folder: its New… shows with none yet
            const routes = group.kinds[0] === "route" && projects; // routes can be made, in the projects
            const fields = group.kinds[0] === "field" && !!workspace; // a field can be made in any folder
            const scenarios = group.kinds[0] === "scenario" && robots; // scenarios can be made, for a robot
            if (!items.length && !newRobot && !routes && !fields && !scenarios) return null;
            const hint = PAGE_HINTS[props.page]?.[group.kinds[0]] ?? group.hint;
            const open = !folded.includes(group.kinds[0]);
            const listId = `${lists}-${group.kinds[0]}`;
            return (
              <section key={group.title} className="group">
                <h2>
                  <button
                    type="button"
                    className="group-fold"
                    aria-expanded={open}
                    aria-controls={listId}
                    onClick={() => fold(group.kinds[0], open)}
                    title={open ? "Fold this group away, to its heading" : "Open this group"}
                    data-testid={`fold-${group.kinds[0]}`}
                  >
                    <span className="fold-mark" aria-hidden="true">
                      {open ? "▾" : "▸"}
                    </span>
                    {group.title} {items.length > 0 && <span className="count">{items.length}</span>}
                  </button>
                  {newRobot && (
                    <button type="button" className="ghost small group-action" onClick={props.onNewRobot} title="Make a robot: draw it, pick its drive and sensors" data-testid="new-robot">
                      New…
                    </button>
                  )}
                  {fields && (
                    <button type="button" className="ghost small group-action" onClick={props.onNewField} title="Make a field: its walls, then its obstacles and pieces" data-testid="new-field">
                      New…
                    </button>
                  )}
                  {scenarios && (
                    <button
                      type="button"
                      className="ghost small group-action"
                      onClick={props.onNewScenario}
                      title="Make a benchmark scenario: a task for a robot to do many times over on the Bench page, each localizer with each controller"
                      data-testid="new-scenario"
                    >
                      New…
                    </button>
                  )}
                  {routes && (
                    <button type="button" className="ghost small group-action" onClick={props.onNewRoute} title="Make an autonomous route for a PROS project: its motions, pauses and the team's functions, each step's end drawn on the field" data-testid="new-route">
                      New…
                    </button>
                  )}
                </h2>
                <ul id={listId} hidden={!open}>
                  {items.map((item) => {
                    const selected = props.picked ? props.picked.includes(item.path) : inUse(item, form, props.shownLog, props.realLog);
                    return (
                      <li key={item.kind + idOf(item)} className="with-menu" onContextMenu={(e) => openMenu(item, e)}>
                        <button
                          className={`item${selected ? " selected" : ""}${fresh === idOf(item) ? " fresh" : ""}`}
                          data-testid={`item-${idOf(item)}`}
                          title={`${item.path}\n${hint}\nRight-click (or the Menu key) for Edit, ${item.kind === "project" ? "Export routes, " : ""}Duplicate and Delete`}
                          aria-pressed={selected}
                          onClick={() => onPick(item)}
                        >
                          <span className="item-name">{item.name}</span>
                          <span className="item-detail">{item.problem ? "" : item.detail}</span>
                          {item.problem && (
                            <span className="item-problem">
                              <span aria-hidden="true">⚠</span> {item.problem}
                            </span>
                          )}
                        </button>
                        <button
                          type="button"
                          className="ghost small item-more"
                          onClick={(e) => openMenu(item, e)}
                          title="Edit, duplicate or delete it (or right-click it)"
                          aria-label={`More for ${item.name}`}
                          aria-haspopup="menu"
                          aria-expanded={!!menu && idOf(menu.item) === idOf(item)}
                          tabIndex={-1} // reached with the Right arrow from its item, not with Tab
                          data-menu-trigger=""
                          data-testid={`menu-${idOf(item)}`}
                        >
                          ⋯
                        </button>
                      </li>
                    );
                  })}
                </ul>
              </section>
            );
          })}
        </div>
      )}
      {menu && (
        <ItemMenu
          key={menu.id}
          label={`${menu.item.name}: what to do with it`}
          at={menu.at}
          onClose={() => closeMenu(menu.id)}
          actions={itemActions(menu.item, workspace?.root ?? "", props.editor, !!props.unsaved[idOf(menu.item)], routed(menu.item), {
            edit: () => props.onEdit(menu.item),
            exportRoutes: () => props.onExportRoutes(menu.item),
            duplicate: async () => show(await props.onDuplicate(menu.item), menu.item.kind), // (a copy is of its original's kind)
            remove: () => props.onDelete(menu.item),
          })}
        />
      )}
    </nav>
  );
}
