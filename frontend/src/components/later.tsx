// The parts of the page that load when they're first used: a page, an editor, a dialog, the
// plots, each a file of its own beside the page's (vite makes one for each import()), so the first
// page opens without them. They come from vexsim itself, on this computer: one is there in a few
// milliseconds, and needs no network.

import type { ComponentType } from "react";
import { useEffect, useRef, useState } from "react";

/** What a part is, which says what's shown in its place while it loads, and if it can't. */
type Kind = "page" | "editor" | "panel" | "dialog";
const OPENING: Record<Kind, string> = { page: "Opening the page…", editor: "Opening the editor…", panel: "Opening…", dialog: "Opening…" };

/** A component that `load`s when it's first shown, and is drawn at once from then on. While a
 * dialog loads the page stays as it is, the keyboard where it was, and the dialog takes it as it
 * opens (only one that's long in coming says so). A part that can't load says so in its place:
 * the rest of the page goes on. */
export function later<P extends object>(kind: Kind, load: () => Promise<ComponentType<P>>): ComponentType<P> {
  let ready: ComponentType<P> | null = null;
  return function Later(props: P) {
    const [, setLoaded] = useState(false);
    const [failed, setFailed] = useState(false);
    useEffect(() => {
      if (ready) return setLoaded(true); // (another of them loaded it meanwhile)
      let current = true;
      load().then(
        (part) => {
          ready = part;
          if (current) setLoaded(true);
        },
        () => current && setFailed(true),
      );
      return () => {
        current = false;
      };
    }, []);
    if (ready) {
      const Part = ready;
      return <Part {...props} />;
    }
    const { active, onClose } = props as { active?: boolean; onClose?: () => void };
    if (active === false) return null; // (an editor behind another)
    if (kind === "dialog") return <WaitingDialog failed={failed} onClose={onClose} />;
    if (failed) return <NotLoaded />;
    return <p className="muted pad">{OPENING[kind]}</p>;
  };
}

/** Why a part didn't load, and what to do: vexsim isn't there to give it, or has another version
 * of it now. */
function NotLoaded() {
  return (
    <div className="banner" role="alert" data-testid="not-loaded">
      <span aria-hidden="true">⚠</span> This part of the page didn't load: vexsim has stopped, or was updated since the page was opened.{" "}
      <button type="button" className="small" onClick={() => location.reload()}>
        Load the page again
      </button>
    </div>
  );
}

/** A dialog that's on its way (shown only if it's long in coming: styles.css), or that didn't
 * load. */
function WaitingDialog(props: { failed: boolean; onClose?: () => void }) {
  const close = useRef<HTMLButtonElement>(null);
  const { failed, onClose } = props;
  useEffect(() => {
    if (failed) close.current?.focus();
  }, [failed]);
  return (
    <div
      className={`overlay${failed ? "" : " waiting"}`}
      role="presentation"
      onClick={onClose}
      onKeyDown={(e) => {
        e.stopPropagation(); // not the page's keys, behind it
        if (e.key === "Escape") onClose?.();
      }}
    >
      <div className="dialog" role={failed ? "alertdialog" : "status"} aria-label={failed ? "It didn't load" : undefined} onClick={(e) => e.stopPropagation()}>
        {failed ? <NotLoaded /> : <p className="muted">{OPENING.dialog}</p>}
        <div className="actions">
          <button type="button" ref={close} onClick={onClose}>
            {failed ? "Close" : "Cancel"}
          </button>
        </div>
      </div>
    </div>
  );
}
