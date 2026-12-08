import type { ReactNode } from "react";
import { useEffect, useRef, useState } from "react";
import { api, reloadHome } from "../api";
import type { AppDialog, Editor } from "../desktop";
import { afterInstall, EDITORS, editorName, folderRows, KEPT, keptNote, menuShown, shortcutsChanged, stopQuestion, unsavedReason } from "../desktop";
import { embedded } from "../host";
import { isActive, latest, useJob } from "../jobs";
import type { About, AppInfo, Folders, Shortcuts } from "../protocol";
import { useRoving } from "../roving";
import { FileLink } from "./FileLink";
import type { MenuAction } from "./ItemMenu";
import { ItemMenu } from "./ItemMenu";
import { JobStatus } from "./JobPanel";
import { ScrollPre } from "./ScrollPre";

/** The app's menu: its button (⋯, for the end of the top bar's toolbar) and the menu it opens
 * (drawn outside the toolbar, whose arrow keys aren't the menu's): Open folder…, Shortcuts to
 * this folder…, Install the VS Code extension…, About this folder… and Stop vexsim, as where
 * the app is allows (desktop.ts). `unsaved`: the editors' files with changes not saved, which
 * Stop vexsim's question names. */
export function useAppMenu(props: { info: AppInfo | null; unsaved: readonly string[]; onDialog: (dialog: AppDialog) => void; onStopped: () => void }) {
  const [at, setAt] = useState<{ x: number; y: number } | null>(null);
  const [shortcuts, setShortcuts] = useState<Shortcuts | null>(null);
  const ready = props.info !== null;
  useEffect(() => {
    if (!ready) return;
    api
      .shortcuts()
      .then(setShortcuts)
      .catch(() => {}); // (none offered)
  }, [ready]);
  const shown = menuShown(props.info, embedded, shortcuts);
  const { onDialog, onStopped } = props;
  // the menu closes as the dialog opens, at once: the keyboard goes back to the menu's button,
  // and the dialog takes it from there (and gives it back there as it closes)
  const dialog = (which: AppDialog) => () => {
    setAt(null);
    onDialog(which);
  };
  const actions: MenuAction[] = [];
  if (shown.openFolder) {
    actions.push({ label: "Open folder…", testid: "app-open-folder", title: "Open another folder: one vexsim was started on, or one inside this one", run: dialog("folders") });
  }
  if (shown.shortcuts) {
    actions.push({ label: "Shortcuts to this folder…", testid: "app-shortcuts", title: "Shortcuts that open this folder in vexsim's own window, with no terminal", run: dialog("shortcuts") });
  }
  if (shown.vscode) {
    actions.push({ label: "Install the VS Code extension…", testid: "app-vscode", title: "vexsim in a panel beside your code, in VS Code or another editor of its kind", run: dialog("vscode") });
  }
  actions.push({ label: "About this folder…", testid: "app-about", title: "Where vexsim keeps this folder's runs and results, its builds and this computer's settings", run: dialog("about") });
  if (shown.stop) {
    actions.push({
      label: "Stop vexsim",
      testid: "app-stop",
      title: "Stop vexsim, as Ctrl+C in its terminal does",
      confirm: stopQuestion(props.unsaved),
      run: async () => {
        await api.quit();
        onStopped();
      },
    });
  }
  const button = (
    <button
      type="button"
      className="ghost small app-menu"
      onClick={(event) => {
        const box = event.currentTarget.getBoundingClientRect();
        setAt(at ? null : { x: box.left, y: box.bottom + 2 });
      }}
      aria-haspopup="menu"
      aria-expanded={!!at}
      aria-label="vexsim's menu"
      title="Open folder, shortcuts, the VS Code extension, where things are kept, stop vexsim"
      data-menu-trigger=""
      data-testid="app-menu"
    >
      <span aria-hidden="true">⋯</span>
    </button>
  );
  const menu = at && <ItemMenu label="vexsim" at={at} actions={actions} onClose={() => setAt(null)} />;
  return { button, menu };
}

/** One of the menu's dialogs. `unsaved`: the editors' files with changes not saved. */
export function AppDialogs(props: { which: AppDialog; info: AppInfo | null; unsaved: readonly string[]; onClose: () => void; onToolchain: () => void }) {
  switch (props.which) {
    case "folders":
      return <FoldersDialog unsaved={props.unsaved} onClose={props.onClose} />;
    case "shortcuts":
      return <ShortcutsDialog info={props.info} onClose={props.onClose} />;
    case "vscode":
      return <VscodeDialog onClose={props.onClose} />;
    case "about":
      return <AboutDialog onClose={props.onClose} onToolchain={props.onToolchain} />;
  }
}

/** A dialog over the page: the keyboard on it as it opens, and back where it was when it
 * closes; Escape or Close closes it. */
function Frame(props: { title: string; testid: string; className: string; onClose: () => void; children: ReactNode }) {
  const box = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const opener = document.activeElement as HTMLElement | null; // (the menu's button)
    box.current?.focus();
    return () => {
      const at = document.activeElement;
      if (opener?.isConnected && (!at || at === document.body)) opener.focus();
    };
  }, []);
  const id = `${props.testid}-title`;
  return (
    <div className="overlay" role="presentation" onClick={props.onClose}>
      <div
        ref={box}
        tabIndex={-1}
        className={`dialog app-dialog ${props.className}`}
        role="dialog"
        aria-modal="true"
        aria-labelledby={id}
        onClick={(e) => e.stopPropagation()}
        onKeyDown={(e) => {
          e.stopPropagation(); // not the run's keys, behind it
          if (e.key === "Escape") props.onClose();
        }}
        data-testid={props.testid}
      >
        <header>
          <h2 id={id}>{props.title}</h2>
          <button type="button" className="ghost small" onClick={props.onClose} data-testid={`${props.testid}-close`}>
            Close
          </button>
        </header>
        {props.children}
      </div>
    </div>
  );
}

// a page still here this long after it was asked to load again was kept by the browser
const STAYED_MS = 2000;

/** Open folder…: the folders vexsim was started on, and those inside this one that vexsim
 * opens as folders of their own. The one picked opens in place of this one, and the page
 * loads again on it. No folder can be typed: one that isn't offered is started on once from
 * outside (a terminal, a shortcut, VS Code), and it's offered from then on. Not while an
 * editor has changes not saved (`unsaved`): the page loading again would lose them, and once
 * the other folder is open, this page can't save them. */
function FoldersDialog(props: { unsaved: readonly string[]; onClose: () => void }) {
  const [folders, setFolders] = useState<Folders | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [opening, setOpening] = useState<string | null>(null);
  const recentList = useRoving<HTMLUListElement>("button", { down: true });
  const insideList = useRoving<HTMLUListElement>("button", { down: true });
  const stayed = useRef<number | undefined>(undefined);
  useEffect(() => {
    api
      .folders()
      .then(setFolders)
      .catch((problem: Error) => setError(problem.message));
    return () => window.clearTimeout(stayed.current);
  }, []);
  const unsaved = unsavedReason(props.unsaved);
  const { onClose } = props;
  const open = async (path: string) => {
    if (unsaved) return;
    setOpening(path);
    setError(null);
    try {
      await api.openFolder(path);
    } catch (problem) {
      setError((problem as Error).message);
      setOpening(null);
      api.folders().then(setFolders, () => {}); // (what's going may have changed)
      return;
    }
    reloadHome();
    // Still here a moment later: the browser kept the page (it asked before leaving it, and
    // was told to stay). It shows the folder left: the dialog closes, and the page's next
    // request, refused, has it say so, with Load it.
    stayed.current = window.setTimeout(() => {
      onClose();
      api.info().catch(() => {});
    }, STAYED_MS);
  };
  const rows = folders && folderRows(folders);
  const busy = !!folders?.busy || !!unsaved || opening !== null;
  const list = (which: "recent" | "inside", roving: typeof recentList) => (
    <ul className="folder-list" {...roving.props} data-testid={`folders-${which}`}>
      {rows?.[which].map((row) => (
        <li key={row.path}>
          <button type="button" disabled={row.open || busy} aria-busy={opening === row.path || undefined} onClick={() => open(row.path)} title={row.path} data-testid={`folder-${row.path}`}>
            <span className="folder-name">{row.name}</span>
            <span className="folder-detail">{row.open ? "open now" : which === "inside" ? row.detail : row.path}</span>
          </button>
        </li>
      ))}
    </ul>
  );
  return (
    <Frame title="Open folder" testid="folders-dialog" className="folders" onClose={props.onClose}>
      <p className="muted small">vexsim opens the folder you pick in place of this one, in this page. A run or a job has to end first, and changes in an editor have to be saved.</p>
      {!folders && !error && <p className="muted small">Looking…</p>}
      {rows && (
        <>
          <h3>Started on before</h3>
          <p className="muted small">The folders vexsim was started on: from a terminal (vexsim ui), a shortcut or VS Code.</p>
          {list("recent", recentList)}
          <h3>Inside this folder</h3>
          {rows.inside.length ? (
            <>
              <p className="muted small">Folders here that vexsim opens as folders of their own. The list beside the page has a PROS project as one item; opened, its robots, fields and saved runs are there too.</p>
              {list("inside", insideList)}
            </>
          ) : (
            <p className="muted small" data-testid="folders-inside-none">
              None: no PROS project here with robots, fields or saved runs of its own, and no folder with its own .vexsim.
            </p>
          )}
        </>
      )}
      <p className="muted small">
        Another folder: start vexsim on it once, from a terminal (<code>vexsim ui FOLDER</code>), a shortcut, or VS Code (Open in vexsim). It's here from then on.
      </p>
      {folders?.busy && (
        <p className="bad small" role="status" data-testid="folders-busy">
          Not now: {folders.busy}.
        </p>
      )}
      {unsaved && (
        <p className="bad small" role="status" data-testid="folders-unsaved">
          Not now: {unsaved}.
        </p>
      )}
      {error && (
        <p className="bad small" role="alert" data-testid="folders-error">
          {error}
        </p>
      )}
    </Frame>
  );
}

/** Shortcuts to this folder…: where this computer keeps them, which are there, and Make or
 * Remove them (vexsim shortcut, and --remove). A shortcut opens the folder in vexsim's own
 * window, with no terminal. */
function ShortcutsDialog(props: { info: AppInfo | null; onClose: () => void }) {
  const [shortcuts, setShortcuts] = useState<Shortcuts | null>(null);
  const [done, setDone] = useState<string | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  useEffect(() => {
    api
      .shortcuts()
      .then(setShortcuts)
      .catch((problem: Error) => setError(problem.message));
  }, []);
  const change = async (making: boolean) => {
    setBusy(true);
    setError(null);
    setDone(null);
    try {
      const answer = await (making ? api.makeShortcuts() : api.removeShortcuts());
      setShortcuts(answer);
      setDone(shortcutsChanged(answer, making));
    } catch (problem) {
      setError((problem as Error).message);
    } finally {
      setBusy(false);
    }
  };
  const made = shortcuts?.places.some((place) => place.made) ?? false;
  const name = props.info?.workspace_name ?? "this folder";
  return (
    <Frame title="Shortcuts to this folder" testid="shortcuts-dialog" className="shortcuts" onClose={props.onClose}>
      <p className="muted small">
        A shortcut opens {name} in vexsim's own window, with no terminal. It runs vexsim with the Python this one runs on, so it works for as long as that Python has vexsim. Same as <code>vexsim shortcut</code>.
      </p>
      {shortcuts?.problem && (
        <p className="bad small" role="alert">
          This computer can't have them: {shortcuts.problem}
        </p>
      )}
      {shortcuts && shortcuts.places.length > 0 && (
        <ul className="kept-list" data-testid="shortcut-places">
          {shortcuts.places.map((place) => (
            <li key={place.label} data-made={place.made}>
              <span className="kept-what">
                {place.label}: {place.made ? "made" : "none"}
              </span>
              <code>{place.path}</code>
            </li>
          ))}
        </ul>
      )}
      {done && (
        <p className="small" role="status" data-testid="shortcuts-done">
          {done}
        </p>
      )}
      {error && (
        <p className="bad small" role="alert" data-testid="shortcuts-error">
          {error}
        </p>
      )}
      <div className="actions">
        <button type="button" onClick={() => change(false)} disabled={busy || !made} data-testid="shortcuts-remove">
          Remove them
        </button>
        <button type="button" className="primary" onClick={() => change(true)} disabled={busy || !shortcuts || !!shortcuts.problem} data-testid="shortcuts-make">
          {made ? "Make them again" : "Make the shortcuts"}
        </button>
      </div>
    </Frame>
  );
}

/** Install the VS Code extension…: in VS Code or another editor of its kind (vexsim vscode
 * --code), as a job whose output shows here; then where to find it in the editor. Or the
 * package alone, to install from the editor's Extensions view. */
function VscodeDialog(props: { onClose: () => void }) {
  const [editor, setEditor] = useState<Editor>("code");
  const [problem, setProblem] = useState<string | null>(null);
  const job = useJob();
  const { follow } = job;
  useEffect(() => {
    // one already going (started before the dialog was closed): follow it again
    api
      .jobs()
      .then((jobs) => {
        const going = latest(jobs, "vscode", true);
        if (going) follow(going.id);
      })
      .catch(() => {});
  }, [follow]);
  const running = isActive(job.job?.state);
  const installed = job.job?.state === "succeeded" ? String(job.job.params.editor ?? editor) : null;
  const install = async () => {
    const failed = await job.start({ kind: "vscode", editor });
    setProblem(failed?.error ?? null);
  };
  const log = job.job?.log ?? [];
  return (
    <Frame title="The VS Code extension" testid="vscode-dialog" className="vscode" onClose={props.onClose}>
      <p className="muted small">
        It shows vexsim in a panel beside your code: a <code>file:line</code> opens in the editor, files are saved through its save dialog, and the colors follow its theme. Same as <code>vexsim vscode</code>.
      </p>
      <div className="vscode-install">
        <label className="field">
          <span>Install it in</span>
          <select value={editor} onChange={(e) => setEditor(e.target.value as Editor)} disabled={running} data-testid="vscode-editor">
            {EDITORS.map(([command, name]) => (
              <option key={command} value={command}>
                {name}
              </option>
            ))}
          </select>
        </label>
        <button type="button" className="primary" onClick={install} disabled={running} data-testid="vscode-install">
          Install
        </button>
      </div>
      {problem && (
        <p className="bad small" role="alert" data-testid="vscode-problem">
          {problem}
        </p>
      )}
      <JobStatus job={job.job} onCancel={job.cancel} log={false} />
      {log.length > 0 && (
        <ScrollPre className="lines app-dialog-log" label="What installing it said" data-testid="vscode-log">
          {log.join("\n")}
        </ScrollPre>
      )}
      {installed && (
        <p className="small" role="status" data-testid="vscode-done">
          {afterInstall(installed)}
        </p>
      )}
      <p className="muted small">
        Or{" "}
        <FileLink className="" href={api.vsixUrl()} name="vexsim.vsix" title="The extension as a .vsix file" testid="vscode-vsix">
          download vexsim.vsix
        </FileLink>{" "}
        and install it from the editor's Extensions view: its … menu, Install from VSIX…. (In {editorName(editor)} or any other of its kind.)
      </p>
    </Frame>
  );
}

/** About this folder…: the folder, where vexsim keeps its runs, results, builds and this
 * computer's settings (each moved by its variable, set before vexsim starts), and the vexsim
 * and Python it runs on. The settings themselves are the Build page's Toolchain. */
function AboutDialog(props: { onClose: () => void; onToolchain: () => void }) {
  const [about, setAbout] = useState<About | null>(null);
  const [error, setError] = useState<string | null>(null);
  useEffect(() => {
    api
      .about()
      .then(setAbout)
      .catch((problem: Error) => setError(problem.message));
  }, []);
  return (
    <Frame title="About this folder" testid="about-dialog" className="about" onClose={props.onClose}>
      {!about && !error && <p className="muted small">Looking…</p>}
      {about && (
        <ul className="kept-list" data-testid="about-kept">
          <li>
            <span className="kept-what">This folder</span>
            <code>{about.folder}</code>
          </li>
          {about.kept.map((kept) => (
            <li key={kept.what} data-testid={`kept-${kept.what}`}>
              <span className="kept-what">{KEPT[kept.what]}</span>
              <code>{kept.path}</code>
              <span className="muted small">{keptNote(kept)}</span>
            </li>
          ))}
          <li>
            <span className="kept-what">vexsim</span>
            <span data-testid="about-version">{about.version}</span>
          </li>
          <li>
            <span className="kept-what">Python</span>
            <span>
              {about.python} <code>{about.executable}</code>
            </span>
          </li>
        </ul>
      )}
      {error && (
        <p className="bad small" role="alert">
          {error}
        </p>
      )}
      <p className="muted small">
        The compiler, LemLib, the physics step and the PROS CLI are this computer's settings:{" "}
        <button type="button" className="ghost small" onClick={props.onToolchain} data-testid="about-toolchain">
          Toolchain, on the Build page
        </button>
      </p>
    </Frame>
  );
}

/** What the page shows once vexsim has been stopped from it. */
export function Stopped() {
  return (
    <main className="stopped" data-testid="stopped">
      <h1>vexsim has stopped</h1>
      <p>Its runs and jobs stopped with it. To use it again, start it again (vexsim ui, or a shortcut), and open the link it prints.</p>
      <p className="muted">You can close this tab.</p>
    </main>
  );
}
