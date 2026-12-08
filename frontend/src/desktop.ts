// The app itself (phase 27): its menu at the end of the top bar (⋯), and what its dialogs say.
// Open folder… opens a folder vexsim was started on (from a terminal, a shortcut, VS Code) or
// one inside the folder open, never one typed in: the browser reaches only folders opened from
// outside it, and the folders inside them. Shortcuts… makes or removes the folder's shortcuts;
// the VS Code extension is installed in a job; About this folder… says where vexsim keeps its
// files; Stop vexsim stops it, as Ctrl+C does.

import type { Folders, Kept, Shortcuts, VscodeJob } from "./protocol";

export type AppDialog = "folders" | "shortcuts" | "vscode" | "about";

/** What the app's menu offers, besides About this folder…. */
export interface MenuShown {
  openFolder: boolean;
  shortcuts: boolean;
  vscode: boolean;
  stop: boolean;
}

/** What the menu offers where the app is: inside VS Code, neither Open folder… (a folder opens
 * in a panel of its own there, from the Explorer's Open in vexsim; this panel is its folder's)
 * nor the extension (it's there); Stop vexsim but where vexsim stops when its page closes (a
 * window of its own, a VS Code panel); Shortcuts… where this computer has them (`shortcuts`:
 * what the server said, null before it has). */
export function menuShown(info: { stops_when_closed?: boolean } | null, host: string | null, shortcuts: Shortcuts | null): MenuShown {
  return {
    openFolder: host === null,
    shortcuts: shortcuts !== null && !shortcuts.problem && shortcuts.places.length > 0,
    vscode: host === null,
    stop: host === null && info !== null && !info.stops_when_closed,
  };
}

export type Editor = NonNullable<VscodeJob["editor"]>;

/** The editors of VS Code's kind the extension installs in: each one's command, and name. */
export const EDITORS: [Editor, string][] = [
  ["code", "VS Code"],
  ["code-insiders", "VS Code Insiders"],
  ["cursor", "Cursor"],
  ["codium", "VSCodium"],
];

export function editorName(editor: string): string {
  return EDITORS.find(([command]) => command === editor)?.[1] ?? editor;
}

/** What to do once the extension is installed, in the editor named. */
export function afterInstall(editor: string): string {
  return `Installed. In ${editorName(editor)}: vexsim: Open the app, from the Command Palette (Ctrl+Shift+P), or Open in vexsim on a folder in the Explorer.`;
}

/** What making or removing the shortcuts did, in a line. */
export function shortcutsChanged(answer: Shortcuts, making: boolean): string {
  const changed = answer.changed ?? [];
  if (!making) return changed.length ? `Removed from the ${listing(changed)}.` : "There were none to remove.";
  const made = answer.places.filter((place) => changed.includes(place.label));
  return made.length ? `Made: ${made.map((place) => `${place.label}, ${place.path}`).join("; ")}.` : "None were made.";
}

/** The words as a list is said: a; a and b; a, b and c. */
export function listing(words: readonly string[]): string {
  return words.length < 2 ? (words[0] ?? "") : `${words.slice(0, -1).join(", ")} and ${words.at(-1)}`;
}

/** The editors' files with changes not saved (workspace paths), as a line says them. */
function notSaved(unsaved: readonly string[]): string {
  return `${listing(unsaved)} ${unsaved.length === 1 ? "has" : "have"} changes not saved`;
}

/** Why Open folder… doesn't open another folder now, for the editors' files with changes not
 * saved: the page loads again on the folder opened, without them. Null for none. */
export function unsavedReason(unsaved: readonly string[]): string | null {
  if (unsaved.length === 0) return null;
  return `${notSaved(unsaved)}: ${unsaved.length === 1 ? "save it or close it" : "save them or close them"} first`;
}

/** Stop vexsim's question: what stops with it, and the changes not saved in the editors' files,
 * which are lost. */
export function stopQuestion(unsaved: readonly string[]): string {
  const lost = unsaved.length ? ` ${notSaved(unsaved)}: they're lost.` : "";
  return `Stop vexsim? A run or a job that's going stops too.${lost} To use it again, start it again: vexsim ui, or a shortcut.`;
}

/** A folder the dialog offers: one vexsim was started on, or one inside this one. */
export interface FolderRow {
  path: string;
  name: string;
  detail: string;
  open: boolean; // the one open now
}

/** The folders the dialog offers, the one open now marked. */
export function folderRows(folders: Folders): { recent: FolderRow[]; inside: FolderRow[] } {
  const row = (choice: Folders["recent"][number]): FolderRow => ({
    path: choice.path,
    name: choice.name,
    detail: choice.detail ?? "",
    open: choice.path === folders.folder,
  });
  return { recent: folders.recent.map(row), inside: folders.inside.map(row) };
}

/** What vexsim keeps in each place About this folder… shows. */
export const KEPT: Record<Kept["what"], string> = {
  runs: "Recorded runs",
  results: "Results: benchmarks, sweeps, calibrations and checks",
  builds: "Builds of PROS projects",
  settings: "This computer's settings, and the folders vexsim was started on",
};

/** Where a place comes from: its variable, or vexsim's own choice (and the variable that
 * moves it, read when vexsim starts). */
export function keptNote(kept: Kept): string {
  return kept.moved ? `set by ${kept.variable}` : `vexsim's own place: ${kept.variable}, set before vexsim starts, moves it`;
}
