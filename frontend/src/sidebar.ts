// The workspace list's groups (components/Sidebar.tsx) fold away by their headings, so a long
// list keeps to what's in use: a team's logs, say, out of the way of its robots and programs.
// Every group starts open. One folded stays folded, in every folder, until it's opened again:
// the browser keeps each group's choice, as it keeps the panels' (layout.ts).

import { useCallback, useState } from "react";
import type { ItemKind } from "./protocol";

const KEY = "vexsim.group."; // and the group's name

/** Where a group's choice is kept: by its name, the first kind of item it lists. */
export function groupKey(group: ItemKind): string {
  return KEY + group;
}

/** Whether a group was folded away when it was last left. */
export function readFolded(group: ItemKind): boolean {
  try {
    return localStorage.getItem(groupKey(group)) === "folded";
  } catch {
    return false; // no storage (private windows): every group open
  }
}

export function keepFolded(group: ItemKind, folded: boolean): void {
  try {
    localStorage.setItem(groupKey(group), folded ? "folded" : "open");
  } catch {
    // nothing is kept
  }
}

/** The groups folded away, with `group` folded too, or open again: as they were if that's
 * what it is already. */
export function withFold(folded: readonly ItemKind[], group: ItemKind, fold: boolean): readonly ItemKind[] {
  if (folded.includes(group) === fold) return folded;
  return fold ? [...folded, group] : folded.filter((name) => name !== group);
}

/** Which of `groups` are folded away, as they were left, and a way to fold one or open it
 * again (kept). */
export function useFolded(groups: readonly ItemKind[]): [readonly ItemKind[], (group: ItemKind, fold: boolean) => void] {
  const [folded, setFolded] = useState<readonly ItemKind[]>(() => groups.filter(readFolded));
  const fold = useCallback((group: ItemKind, away: boolean) => {
    keepFolded(group, away);
    setFolded((now) => withFold(now, group, away));
  }, []);
  return [folded, fold];
}
