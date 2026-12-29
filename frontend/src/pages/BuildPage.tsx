import { Fragment, useEffect, useMemo, useState } from "react";
import { api } from "../api";
import { JobStatus } from "../components/JobPanel";
import { Lines, Problems } from "../components/ConsolePanel";
import { ExportDialog } from "../components/ExportDialog";
import { RoutinesView } from "../components/RoutinesView";
import { Toolchain, usePreferences } from "../components/Toolchain";
import { isActive, latest, useJob } from "../jobs";
import type { Editor } from "../problems";
import { compilerProblems, shortPath } from "../problems";
import type { WorkspaceInfo } from "../protocol";
import { exportsRoutes } from "../routines";
import { compilerToCheck, parallelCompiles } from "../toolchain";

/** `vexsim build`, `vexsim doctor` and `vexsim routines`: the workspace's PROS projects, built
 * (or built for a debugger), with their errors as links, each one's routines, and its routes
 * exported as routines; and a check of the compiler. */
export function BuildPage(props: {
  workspace: WorkspaceInfo | null;
  root: string;
  editor: Editor;
  project: string | null;
  onProject: (path: string) => void;
  rescans: number; // the folder was read again: so are the routines shown
  unsavedRoutes: readonly string[]; // routes with changes not saved, in the maker
  onExported: () => void; // a project's routes were written into it as routines
}) {
  const projects = useMemo(() => props.workspace?.items.filter((i) => i.kind === "project") ?? [], [props.workspace]);
  const items = props.workspace?.items;
  const routed = useMemo(() => new Set(projects.filter((p) => exportsRoutes(p, items ?? [])).map((p) => p.path)), [projects, items]);
  const build = useJob();
  const doctor = useJob();
  const building = isActive(build.job?.state);
  const [problem, setProblem] = useState<string | null>(null);
  const [parallel, setParallel] = useState(""); // parallel compiles, as typed ("": one per core)
  const preferences = usePreferences();
  const [shown, setShown] = useState<string[]>([]); // the projects whose routines are shown
  const [exporting, setExporting] = useState<string | null>(null); // the project whose routes are being exported
  const toggle = (project: string) => setShown((open) => (open.includes(project) ? open.filter((p) => p !== project) : [...open, project]));
  const { follow: followBuild } = build;
  const { follow: followDoctor } = doctor;

  useEffect(() => {
    // pick up a build or a check that's still going (from before a reload, or a run's build)
    api
      .jobs()
      .then((jobs) => {
        const running = latest(jobs, "build", true);
        if (running) followBuild(running.id);
        const checking = latest(jobs, "doctor", true);
        if (checking) followDoctor(checking.id);
      })
      .catch(() => {});
  }, [followBuild, followDoctor]);

  const start = async (project: string, debug: boolean) => {
    props.onProject(project);
    const compiles = parallelCompiles(parallel);
    if ("error" in compiles) return setProblem(compiles.error);
    const failed = await build.start({ kind: "build", project, debug, workers: compiles.workers });
    setProblem(failed?.error ?? null);
  };
  const named = compilerToCheck(preferences.info, preferences.draft); // the g++ the check checks

  const job = build.job;
  const builtProject = typeof job?.params.project === "string" ? job.params.project : null;
  const result = job?.state === "succeeded" ? (job.result as { executable: string; linked: boolean; compiled: number; total: number; seconds: number; debug?: boolean } | null) : null;
  const problems = useMemo(() => compilerProblems((job?.log ?? []).join("\n")), [job?.log]);
  const doctorLines = doctor.job?.log ?? [];

  return (
    <div className="page" data-testid="build-page">
      <header className="page-head">
        <h1>Build</h1>
        <p className="muted">
          PROS projects build as they do for a run (only what changed compiles again); a debug build (<code>-O0 -g</code>) is for stepping
          through the code in a debugger. Same as <code>vexsim build</code> and <code>vexsim doctor</code>.
        </p>
      </header>
      <section className="card">
        <h2>PROS projects</h2>
        <div className="form-row">
          <label className="field narrow-ish" title="How many files compile at once (vexsim build --jobs): fewer leave the computer freer while it builds">
            <span>Parallel compiles</span>
            <input inputMode="numeric" value={parallel} placeholder="one per core" onChange={(e) => setParallel(e.target.value)} data-testid="build-jobs" />
          </label>
        </div>
        {projects.length === 0 ? (
          <p className="muted">No PROS projects (folders with a project.pros) in this workspace.</p>
        ) : (
          <table className="data" data-testid="projects">
            <thead>
              <tr>
                <th>Project</th>
                <th>Folder</th>
                <th>
                  <span className="visually-hidden">What to do with it</span>
                </th>
              </tr>
            </thead>
            <tbody>
              {projects.map((project) => {
                const open = shown.includes(project.path);
                return (
                  <Fragment key={project.path}>
                    <tr className={props.project === project.path ? "chosen" : undefined}>
                      <td>
                        <b>{project.name}</b> <span className="muted small">{project.detail}</span>
                      </td>
                      <td className="muted small">{project.path}</td>
                      <td>
                        <div className="row-actions">
                          <button type="button" className="small" disabled={building} onClick={() => start(project.path, false)} data-testid={`build-${project.path}`}>
                            Build
                          </button>
                          <button type="button" className="small" disabled={building} onClick={() => start(project.path, true)} title="Compile with -O0 -g, for a debugger" data-testid={`build-debug-${project.path}`}>
                            Debug build
                          </button>
                          <button
                            type="button"
                            className="small"
                            aria-expanded={open}
                            onClick={() => toggle(project.path)}
                            title="Its autonomous routines (include/custom/auton.hpp): where each is defined and starts, and what isn't one"
                            data-testid={`routines-${project.path}`}
                          >
                            Routines
                          </button>
                          <button
                            type="button"
                            className="small"
                            disabled={!routed.has(project.path)}
                            onClick={() => setExporting(project.path)}
                            title={
                              routed.has(project.path)
                                ? "Write its routes (routes/) into it as routines, for the robot: see what changes before it's written"
                                : project.libraries?.includes("fblib") && !project.libraries.includes("lemlib")
                                  ? "Its routines are C++ in its auton file: there's nothing to export"
                                  : "It has no routes (routes/) to export"
                            }
                            data-testid={`build-export-${project.path}`}
                          >
                            Export routes…
                          </button>
                        </div>
                      </td>
                    </tr>
                    {open && (
                      <tr className="project-routines">
                        <td colSpan={3}>
                          <RoutinesView project={project.path} root={props.root} editor={props.editor} rescans={props.rescans} />
                        </td>
                      </tr>
                    )}
                  </Fragment>
                );
              })}
            </tbody>
          </table>
        )}
        {problem && (
          <div className="problem" role="alert">
            <strong>
              <span aria-hidden="true">⚠</span> {problem}
            </strong>
          </div>
        )}
        {job && (
          <div className="stack">
            <h3>
              {job.title}
              {builtProject && <span className="muted small"> · {shortPath(props.root, builtProject)}</span>}
            </h3>
            <JobStatus job={job} onCancel={build.cancel} log={false} />
            {result && (
              <p data-testid="build-result">
                {result.linked ? `Built: ${result.compiled} of ${result.total} sources compiled` : "Up to date: nothing to compile"} in {result.seconds.toFixed(1)} s
                {result.debug ? ", for a debugger" : ""}. <span className="muted small">{result.executable}</span>
              </p>
            )}
            {problems.length > 0 && <Problems problems={problems} root={props.root} editor={props.editor} testid="build-problems" />}
            {job.log.length > 0 && (
              <Lines lines={job.log.map((text) => ({ kind: "build", text }))} root={props.root} editor={props.editor} empty="The build's output appears here." testid="build-log" />
            )}
          </div>
        )}
      </section>
      <section className="card">
        <h2>Compiler</h2>
        <p className="muted">
          Is there a g++ that builds PROS projects for vexsim, and do they run? It compiles and runs a small test program. It also says which physics step the simulator takes: its own, compiled with the same g++ (faster), or the Python one.
        </p>
        <div className="actions actions-row">
          <button type="button" onClick={() => doctor.start({ kind: "doctor", cxx: named })} disabled={isActive(doctor.job?.state)} data-testid="doctor">
            Check the compiler
          </button>
          <span className="muted small" data-testid="doctor-which">
            {named ? `${named}, as Toolchain below has it (saved or not)` : "the one builds use"}
          </span>
        </div>
        {doctor.job && (
          <div className="stack">
            <JobStatus job={doctor.job} onCancel={doctor.cancel} log={false} />
            <ul className="checks" data-testid="doctor-lines">
              {doctorLines.map((line, i) => {
                const ok = line.startsWith("[ ok ]");
                const bad = line.startsWith("[FAIL]");
                return (
                  <li key={i} className={ok ? "ok" : bad ? "bad" : undefined}>
                    {ok && <span aria-label="passed">✓</span>}
                    {bad && <span aria-label="failed">✗</span>}
                    <span>{ok || bad ? line.slice(6).trim() : line}</span>
                  </li>
                );
              })}
            </ul>
          </div>
        )}
      </section>
      <Toolchain preferences={preferences} />
      {exporting && <ExportDialog project={exporting} unsaved={props.unsavedRoutes} onClose={() => setExporting(null)} onExported={props.onExported} />}
    </div>
  );
}
