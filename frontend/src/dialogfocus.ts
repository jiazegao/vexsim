// A dialog's keyboard: the dialog takes it as it opens, and as it closes it goes back to what
// opened it, unless something else has it by then.

import type { RefObject } from "react";
import { useEffect, useRef } from "react";

/** For what has the keyboard first in a dialog: its first box (its text selected), or the dialog
 * itself, for Escape. */
export function useDialogFocus<T extends HTMLElement>(): RefObject<T | null> {
  const first = useRef<T>(null);
  const opener = useRef(document.activeElement); // (as the dialog is first drawn, before it takes the keyboard)
  useEffect(() => {
    first.current?.focus();
    if (first.current instanceof HTMLInputElement) first.current.select();
    const from = opener.current;
    return () => {
      const at = document.activeElement;
      if (from instanceof HTMLElement && from.isConnected && (!at || at === document.body)) from.focus();
    };
  }, []);
  return first;
}
