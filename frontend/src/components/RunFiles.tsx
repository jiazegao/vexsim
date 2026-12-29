import { useCallback, useRef, useState } from "react";
import { api } from "../api";
import type { RunFile, RunRecord } from "../protocol";
import type { RunFileActions } from "../runfiles";
import { fileSections, filesNote } from "../runfiles";
import { ItemMenu } from "./ItemMenu";

/** A recorded run's files, in a menu under the button that asked for them (a run's Files, in
 * the Runs list and under the timeline): what its code wrote to its SD card, each to download,
 * and a log to play on the field, follow, fit or check. One menu at a time, wherever it's opened. */
export function useRunFiles(act: RunFileActions) {
  const [menu, setMenu] = useState<{ run: RunRecord; files: RunFile[]; error: string | null; at: { x: number; y: number }; from: string; id: number } | null>(null);
  const [asking, setAsking] = useState<string | null>(null); // the button whose run's files are being fetched
  const opened = useRef(0);
  const shown = menu ? `${menu.from}:${menu.run.id}` : null;

  /** Its files' menu, below `button` (again: put away). `from`: where the button is. */
  const open = useCallback(
    async (run: RunRecord, button: HTMLElement, from: string) => {
      if (shown === `${from}:${run.id}`) {
        setMenu(null);
        return;
      }
      const box = button.getBoundingClientRect();
      const at = { x: box.left, y: box.bottom + 2 };
      setAsking(`${from}:${run.id}`);
      let files: RunFile[] = [];
      let error: string | null = null;
      try {
        files = await api.runFiles(run.id);
      } catch (problem) {
        error = `Couldn't list its files: ${(problem as Error).message}`;
      }
      setAsking(null);
      setMenu({ run, files, error, at, from, id: ++opened.current });
    },
    [shown],
  );

  const id = menu?.id;
  const close = useCallback(() => setMenu((now) => (now?.id === id ? null : now)), [id]);
  const none = menu && !menu.files.length && !menu.error ? [{ label: "No files", testid: "run-files-none", disabled: "Its code wrote nothing to its SD card" }] : [];
  const element = menu && (
    <ItemMenu
      key={menu.id}
      label={`The files of ${menu.run.name}`}
      at={menu.at}
      note={menu.error ?? filesNote(menu.run)}
      actions={none}
      sections={fileSections(menu.run, menu.files, act)}
      onClose={close}
    />
  );
  return { open, shown, asking, menu: element };
}

export type RunFiles = ReturnType<typeof useRunFiles>;

/** The button that opens a run's files; `from`: where it is (the timeline, the list). */
export function FilesButton(props: { run: RunRecord; files: RunFiles; from: string; testid: string }) {
  const { run, files, from } = props;
  const mine = `${from}:${run.id}`;
  return (
    <button
      type="button"
      className="ghost small"
      onClick={(event) => files.open(run, event.currentTarget, from)}
      aria-haspopup="menu"
      aria-expanded={files.shown === mine}
      aria-busy={files.asking === mine || undefined}
      title="What the run's code wrote to its SD card: each file to download, and a log to play on the field, follow, fit or check"
      data-menu-trigger=""
      data-testid={props.testid}
    >
      Files
    </button>
  );
}
