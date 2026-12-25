import { useState } from "react";

/** A line to paste somewhere else (a route, a project's C++), with a button that copies it. */
export function Snippet(props: { text: string; testid: string; copyTestid: string }) {
  const [copied, setCopied] = useState(false);
  const copy = async () => {
    try {
      await navigator.clipboard.writeText(props.text);
      setCopied(true);
    } catch {
      setCopied(false); // (no clipboard here: the line can be selected and copied by hand)
    }
  };
  return (
    <div className="form-row">
      <code className="snippet" data-testid={props.testid}>
        {props.text}
      </code>
      <button type="button" className="small" onClick={copy} data-testid={props.copyTestid}>
        {copied ? "Copied" : "Copy"}
      </button>
    </div>
  );
}
