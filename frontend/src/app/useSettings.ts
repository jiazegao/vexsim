// The settings the run form's program says it reads from its environment (vexsim::setting in
// robot code, bot.setting in a Python program): what it said the last time it ran, which the
// server keeps, or what the run on show says, once it has. The run bar offers them as a form.

import { useEffect, useState } from "react";
import { api } from "../api";
import type { ProgramSetting } from "../protocol";
import type { SessionStore } from "../session";
import { useStore } from "../useStore";

const NONE: ProgramSetting[] = [];

export function useSettings(deps: { ready: boolean; program: string; rescans: number; store: SessionStore | null }): ProgramSetting[] {
  const { ready, program, rescans, store } = deps;
  const [kept, setKept] = useState<{ program: string; settings: ProgramSetting[] }>({ program: "", settings: NONE });
  useStore(store);
  // the live run's, if it's a run of this program and has said them
  const running = store?.scene?.spec.program ?? store?.info?.spec.program ?? null;
  const said = store && running === program ? store.settings : null;

  useEffect(() => {
    if (!ready || !program) {
      setKept({ program: "", settings: NONE });
      return;
    }
    let current = true;
    api
      .settings(program)
      .then((result) => current && setKept({ program, settings: result.settings }))
      .catch(() => current && setKept({ program, settings: NONE }));
    return () => {
      current = false;
    };
  }, [ready, program, rescans]);

  if (said) return said;
  return kept.program === program ? kept.settings : NONE;
}
