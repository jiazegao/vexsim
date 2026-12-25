// How the page names what's open in its editors: a file by its path, and an FBLib routine by its
// file and its own name, in its tab, its address and the list. (Apart from what reads and draws
// them, routine.ts and configdoc.ts: those are the editors', loaded with them.)

/** A config's file name, for its tab. */
export function fileName(path: string): string {
  return path.split("/").pop() || path;
}

/** How an editor tab names a routine: its file, then this, then its name. */
export const ROUTINE_MARK = "#routine=";

export function routineKey(file: string, routine: string): string {
  return `${file}${ROUTINE_MARK}${routine}`;
}

/** A tab's key as its file and its routine (null: a route's YAML, the file alone). */
export function splitKey(key: string): { file: string; routine: string | null } {
  const at = key.indexOf(ROUTINE_MARK);
  return at < 0 ? { file: key, routine: null } : { file: key.slice(0, at), routine: key.slice(at + ROUTINE_MARK.length) };
}

/** An editor tab's title: a routine's name and its file, or the file. */
export function tabTitle(key: string): string {
  const { file, routine } = splitKey(key);
  return routine === null ? file : `${routine}, in ${file}`;
}

/** The PROS project (a workspace path, "." for the workspace itself) a file of the workspace
 * is in, among the workspace's projects. */
export function projectOfFile(file: string, projects: readonly string[]): string {
  const holding = projects.filter((p) => p === "." || file.startsWith(`${p}/`)).sort((a, b) => b.length - a.length);
  return holding[0] ?? ".";
}
