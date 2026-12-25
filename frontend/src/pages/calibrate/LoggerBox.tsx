import { useEffect, useRef, useState } from "react";
import { api } from "../../api";
import { fileBadge, loggerSays, wroteSays } from "../../autoncheck";
import type { ProjectLogger } from "../../protocol";

/** vexsim's logger in the competition code (`vexsim logger add`): whether it's there as vexsim
 * has it, and whether the code starts a log; a button to add it; what src/main.cpp adds. Read
 * again whenever the window gets the focus back, as the workspace's list is: the code edited in
 * your editor meanwhile. */
export function LoggerBox(props: { project: string }) {
  const { project } = props;
  const shown = useRef(project); // the project picked now (an answer for another is dropped)
  shown.current = project;
  const [logger, setLogger] = useState<ProjectLogger | null>(null);
  const [problem, setProblem] = useState<string | null>(null);
  const [wrote, setWrote] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [copied, setCopied] = useState(false);
  const [looks, setLooks] = useState(0); // the window got the focus back: look again
  const asked = useRef(0); // the last one asked for is the one shown: a look from before it was added isn't

  useEffect(() => {
    let last = -Infinity;
    const look = () => {
      if (document.visibilityState !== "visible" || performance.now() - last < 1000) return;
      last = performance.now();
      setLooks((n) => n + 1);
    };
    window.addEventListener("focus", look);
    document.addEventListener("visibilitychange", look);
    return () => {
      window.removeEventListener("focus", look);
      document.removeEventListener("visibilitychange", look);
    };
  }, []);
  useEffect(() => setWrote(null), [project]);
  useEffect(() => {
    const mine = ++asked.current;
    if (!project) return setLogger(null);
    api
      .logger(project)
      .catch((error: Error) => ({ problem: { error: error.message, issues: [] } }))
      .then((found) => {
        if (mine !== asked.current) return; // (another project picked meanwhile, say)
        if ("ok" in found) {
          setLogger(found.ok);
          setProblem(null);
        } else {
          setLogger(null);
          setProblem(found.problem.error);
        }
      });
  }, [project, looks]);

  const add = async () => {
    setBusy(true);
    try {
      const found = await api.addLogger(project).catch((error: Error) => ({ problem: { error: error.message, issues: [] } }));
      if (shown.current !== project) return; // (another project picked meanwhile: its card stands)
      if ("ok" in found) {
        asked.current++;
        setLogger(found.ok);
        setProblem(null);
        setWrote(wroteSays(found.ok.wrote));
      } else setProblem(found.problem.error);
    } finally {
      setBusy(false);
    }
  };
  const copy = async () => {
    try {
      await navigator.clipboard.writeText(logger?.main_cpp ?? "");
      setCopied(true);
    } catch {
      setCopied(false); // (no clipboard here: the lines can be selected and copied by hand)
    }
  };

  if (!project) return null;
  if (!logger) return problem ? <p className="small warning-text">{problem}</p> : null;
  const says = loggerSays(logger);
  const missing = logger.files.some((f) => f.state !== "same");
  return (
    <div className="logger-box" data-testid="logger">
      <p className={`small${says.ok ? " muted" : " warning-text"}`} data-testid="logger-says">
        {says.ok ? "" : "⚠ "}
        {says.text}
      </p>
      <ul className="files small" data-testid="logger-files">
        {logger.files.map((f) => (
          <li key={f.path}>
            <code>{f.path}</code> <span className={`badge${f.state === "different" ? " warning" : ""}`}>{fileBadge(f.state)}</span>
          </li>
        ))}
      </ul>
      <div className="form-row">
        <button type="button" disabled={busy || !missing} onClick={add} title="Copies its two files into the project, as vexsim logger add does" data-testid="logger-add">
          {missing ? "Add vexsim's logger" : "The logger is in the project"}
        </button>
        {wrote && (
          <span className="muted small" data-testid="logger-wrote">
            {wrote}
          </span>
        )}
      </div>
      {problem && <p className="small warning-text">{problem}</p>}
      <details open={!says.ok} data-testid="logger-how">
        <summary className="small">What src/main.cpp adds, to log</summary>
        <p className="muted small">
          {logger.lemlib
            ? "LemLib's pose, logged with everything else (the check needs a pose of your code's), and a log started with the routine's name: vexsim finds the routine by it (Left 40 is left40())."
            : "A log started with the routine's name (vexsim finds the routine by it: Left 40 is left40()); vexsim_log::pose() adds your code's pose, which the check needs (include/vexsim_log.hpp says how)."}{" "}
          It saves itself when autonomous ends, to the card as /usd/vexsim_0001_left_40.csv, numbered up from there.
        </p>
        <div className="form-row">
          <pre className="snippet grow" data-testid="logger-main">
            {logger.main_cpp}
          </pre>
          <button type="button" className="small" onClick={copy}>
            {copied ? "Copied" : "Copy"}
          </button>
        </div>
      </details>
    </div>
  );
}
