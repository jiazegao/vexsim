import { useEffect, useState } from "react";
import { api } from "../api";
import type { Editor } from "../problems";
import type { ProjectRoutines } from "../protocol";
import { inProject, routineStart } from "../routines";
import { PlaceLink } from "./ConsolePanel";

/** A PROS project's routines, as `vexsim routines` lists them: each function its
 * include/custom/auton.hpp declares that takes nothing, the file that defines it and where its
 * setPose starts the robot; what the header declares that isn't a routine, and why. Read again
 * whenever the folder is (`rescans`). */
export function RoutinesView(props: { project: string; root: string; editor: Editor; rescans: number }) {
  const { project, root, editor } = props;
  const [listed, setListed] = useState<ProjectRoutines | null>(null);
  const [error, setError] = useState<string | null>(null);
  useEffect(() => {
    let current = true;
    api
      .routines(project)
      .then((found) => {
        if (!current) return;
        setListed("ok" in found ? found.ok : null);
        setError("ok" in found ? null : found.problem.error);
      })
      .catch((problem: Error) => current && setError(problem.message));
    return () => {
      current = false;
    };
  }, [project, props.rescans]);
  const testid = `routines-list-${project}`;
  if (error) {
    return (
      <p className="bad small" role="alert" data-testid={testid}>
        Couldn't read its routines: {error}
      </p>
    );
  }
  if (!listed) return <p className="muted small">Reading its routines…</p>;
  if (!listed.found) {
    return (
      <p className="muted small" data-testid={testid}>
        It has no {listed.header}, so no routines to pick: a run runs its autonomous() as it is. A routine is a function that header declares that takes nothing.
      </p>
    );
  }
  const header = inProject(project, listed.header);
  const at = (line: number) => ({ file: header, line, column: null });
  return (
    <div className="routines" data-testid={testid}>
      <p className="small">
        Routines in{" "}
        <PlaceLink place={at(1)} root={root} editor={editor}>
          {listed.header}
        </PlaceLink>
        : pick one in the run bar's Routine to run it in place of the one the project's autonomous() calls (vexsim run --routine NAME).
      </p>
      {listed.routines.length === 0 ? (
        <p className="muted small">None: it declares no function that takes nothing.</p>
      ) : (
        <table className="data compact" data-testid="routines-table">
          <thead>
            <tr>
              <th>Routine</th>
              <th>Defined in</th>
              <th title="Where its chassis.setPose puts the robot: x, y in inches and its heading counter-clockwise from +x, as the run bar's start takes them, and LemLib's θ">Starts at</th>
            </tr>
          </thead>
          <tbody>
            {listed.routines.map((routine) => {
              const start = routineStart(routine);
              return (
                <tr key={routine.name} data-testid={`routine-${routine.name}`}>
                  <td>
                    <PlaceLink place={at(routine.line)} root={root} editor={editor}>
                      <code>{routine.name}()</code>
                    </PlaceLink>
                  </td>
                  <td>
                    {routine.source ? (
                      <PlaceLink place={{ file: inProject(project, routine.source), line: 1, column: null }} root={root} editor={editor}>
                        {routine.source}
                      </PlaceLink>
                    ) : (
                      <span className="bad">vexsim can't tell which file defines it, so a run can't pick it</span>
                    )}
                  </td>
                  <td>{start ?? <span className="muted">its code doesn't say</span>}</td>
                </tr>
              );
            })}
          </tbody>
        </table>
      )}
      {listed.others.length > 0 && (
        <>
          <p className="small">Not routines:</p>
          <ul className="small routines-others" data-testid="routines-others">
            {listed.others.map((other) => (
              <li key={`${other.line}:${other.name}`}>
                <PlaceLink place={at(other.line)} root={root} editor={editor}>
                  <code>{other.name}()</code>
                </PlaceLink>{" "}
                (line {other.line}) {other.why}
              </li>
            ))}
          </ul>
        </>
      )}
    </div>
  );
}
