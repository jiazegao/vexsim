// The saved result a page has on show, asked for by its id (or a benchmark run at a terminal, by
// its folder). Two opened quickly can answer in
// either order, a job can end while another result is being opened, and one can be deleted
// meanwhile: the last one asked for is the one shown, and never one that's gone.

import { useCallback, useRef, useState } from "react";
import { api } from "./api";
import type { ResultAbout, ResultKind } from "./protocol";

export interface Opened<T> {
  shown: T | null;
  /** Show the result with this id, in place of the one on show or on its way. `read`: how it's
   * read, if it isn't one the app keeps. */
  open: (id: string, read?: (id: string) => Promise<T>) => void;
  /** Show none, nor one on its way. */
  close: () => void;
  /** This one is deleted: it isn't shown, nor if it's on its way. */
  gone: (id: string) => void;
}

/** `failed` hears why a result didn't open (the last one asked for: another's is no news). */
export function useOpened<T extends { about: ResultAbout }>(kind: ResultKind, failed: (why: string) => void): Opened<T> {
  const [shown, setShown] = useState<T | null>(null);
  const asked = useRef<{ id: string } | null>(null); // the one on its way
  const tell = useRef(failed);
  tell.current = failed;
  const open = useCallback(
    async (id: string, read: (id: string) => Promise<T> = (kept) => api.result<T>(kind, kept)) => {
      const mine = { id };
      asked.current = mine;
      try {
        const found = await read(id);
        if (asked.current === mine) setShown(found);
      } catch (error) {
        if (asked.current === mine) tell.current((error as Error).message);
      }
    },
    [kind],
  );
  const close = useCallback(() => {
    asked.current = null;
    setShown(null);
  }, []);
  const gone = useCallback((id: string) => {
    if (asked.current?.id === id) asked.current = null;
    setShown((now) => (now?.about.id === id ? null : now));
  }, []);
  return { shown, open, close, gone };
}
