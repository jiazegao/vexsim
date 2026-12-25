import type { ReactNode } from "react";

/** A link into the guide: a click goes there in the app; its address opens it in another tab. */
export function GuideLink(props: { to: { href: string; go: () => void }; testid?: string; children: ReactNode }) {
  return (
    <a
      href={props.to.href}
      onClick={(event) => {
        if (event.button !== 0 || event.ctrlKey || event.metaKey || event.shiftKey) return;
        event.preventDefault();
        props.to.go();
      }}
      data-testid={props.testid}
    >
      {props.children}
    </a>
  );
}
