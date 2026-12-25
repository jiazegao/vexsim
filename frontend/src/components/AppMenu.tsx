import { useEffect, useState } from "react";
import { api } from "../api";
import type { AppDialog } from "../desktop";
import { menuShown, stopQuestion } from "../desktop";
import { embedded } from "../host";
import type { AppInfo, Shortcuts } from "../protocol";
import type { MenuAction } from "./ItemMenu";
import { ItemMenu } from "./ItemMenu";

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
