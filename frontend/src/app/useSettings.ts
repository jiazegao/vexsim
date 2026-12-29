// The settings the run form's program says it reads from its environment (vexsim::setting in
// robot code, bot.setting in a Python program): what the run on show says, once it has; else
// what it said the last time it ran, which the server keeps; else, for a program that hasn't
// run here yet, what it says when the server asks it (it is built, if it's a project, and run
// until its initialize() is over). The run bar offers them as a form.

import { useEffect, useRef, useState } from "react";
import { api } from "../api";
import type { ProgramSetting } from "../protocol";
import type { SessionStore } from "../session";
import { useStoreOutline } from "../useStore";

export interface Settings {
  settings: ProgramSetting[];
  finding: boolean; // the program is being asked: nothing is known of it yet
  problem: string | null; // why it couldn't be asked
}

const NONE: ProgramSetting[] = [];
const NOTHING = { program: "", settings: NONE, finding: false, problem: null as string | null };

export function useSettings(deps: { ready: boolean; program: string; robot: string; field: string; rescans: number; store: SessionStore | null }): Settings {
  const { ready, program, robot, field, rescans, store } = deps;
  const [kept, setKept] = useState(NOTHING);
  // a program that couldn't be asked isn't asked again until the folder has changed
  const refused = useRef({ program: "", rescans: -1, problem: "" });
  useStoreOutline(store);
  // the live run's, if it's a run of this program and has said them
  const running = store?.scene?.spec.program ?? store?.info?.spec.program ?? null;
  const said = store && running === program ? store.settings : null;

  useEffect(() => {
    if (!ready || !program) {
      setKept(NOTHING);
      return;
    }
    let current = true;
    const keep = (settings: ProgramSetting[], finding = false, problem: string | null = null) => {
      if (current) setKept({ program, settings, finding, problem });
    };
    (async () => {
      try {
        const last = await api.settings(program);
        if (last.known || !robot) return keep(last.settings);
        const before = refused.current;
        if (before.program === program && before.rescans === rescans) return keep(NONE, false, before.problem);
        keep(NONE, true); // it hasn't run here: ask it
        const found = await api.findSettings({ robot, program, field: field || null });
        if (!found.known) refused.current = { program, rescans, problem: found.problem ?? "it didn't say" };
        keep(found.settings, false, found.known ? null : (found.problem ?? "it didn't say"));
      } catch (error) {
        keep(NONE, false, (error as Error).message);
      }
    })();
    return () => {
      current = false;
    };
  }, [ready, program, robot, field, rescans]);

  if (said) return { settings: said, finding: false, problem: null };
  return kept.program === program ? kept : NOTHING;
}
