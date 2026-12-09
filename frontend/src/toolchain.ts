// This computer's settings for builds and runs (the Build page's Toolchain card): the compiler,
// LemLib's source and version, the physics step and the PROS CLI. Each is an environment
// variable vexsim reads; one set before vexsim started wins, and the card shows it as it is.

import type { Preferences, PreferencesInfo } from "./protocol";

export type Settings = Required<Preferences>;
export type SettingKey = keyof Settings;

/** A setting as the card has it: its label, what vexsim does with it left empty, what it's for. */
export interface SettingField {
  key: SettingKey;
  label: string;
  empty: string;
  hint: string;
}

export const FIELDS: readonly SettingField[] = [
  {
    key: "cxx",
    label: "Compiler",
    empty: "g++ on PATH (on Windows, MSYS2's)",
    hint: "The g++ that builds PROS projects: its name on PATH (g++-15) or its full path. A Mac needs one: Homebrew's g++-NN.",
  },
  {
    key: "lemlib_source",
    label: "LemLib source",
    empty: "LemLib's own, downloaded once",
    hint: "A LemLib checkout to build LemLib from, offline: its full path (the folder with src/lemlib and include/lemlib).",
  },
  {
    key: "lemlib_version",
    label: "LemLib version",
    empty: "as the project's project.pros says",
    hint: "The LemLib to use for a project whose project.pros doesn't say which (0.5.6, say).",
  },
  {
    key: "step",
    label: "Physics step",
    empty: "",
    hint: "Which physics step the simulator takes. Python gives the same digits on every computer; the compiled one gives the same numbers, faster. Check takes both at every step and stops a run where they differ: several times slower, for diagnosing the physics.",
  },
  {
    key: "pros",
    label: "PROS CLI",
    empty: "pros, on PATH",
    hint: "The PROS CLI collecting calibration logs over USB runs (pros terminal): its name on PATH or its full path, where pros isn't on PATH.",
  },
];

/** The physics step's choices: its value, and its words. */
export const STEPS: readonly (readonly [Settings["step"], string])[] = [
  ["", "automatic: compiled where it builds, else Python"],
  ["python", "Python"],
  ["compiled", "compiled"],
  ["check", "check: both, compared at every step (slow; to find where they differ)"],
];

export function emptySettings(): Settings {
  return { cxx: "", lemlib_source: "", lemlib_version: "", step: "", pros: "" };
}

/** The card's draft of what the server has saved. */
export function draftOf(info: PreferencesInfo): Settings {
  return { ...emptySettings(), ...info.saved };
}

/** What a setting's box shows: where an environment variable set it before vexsim started, its
 * value and that variable (it can't be changed here); else the draft. */
export function shownValue(info: PreferencesInfo, draft: Settings, key: SettingKey): { value: string; setBy: string | null } {
  const fixed = info.environment[key];
  if (fixed !== undefined) return { value: fixed, setBy: info.variables[key] ?? key };
  return { value: draft[key], setBy: null };
}

/** Whether the draft is other than what's saved. */
export function changedFrom(info: PreferencesInfo, draft: Settings): boolean {
  const saved = draftOf(info);
  return FIELDS.some(({ key }) => draft[key].trim() !== saved[key]);
}

/** The g++ "Check the compiler" checks: the one in the Compiler box, saved or not, unless the
 * environment named one when vexsim started (it wins); null: the one builds use. */
export function compilerToCheck(info: PreferencesInfo | null, draft: Settings): string | null {
  if (!info || info.environment.cxx !== undefined) return null;
  return draft.cxx.trim() || null;
}

/** "Parallel compiles" as typed: a whole number from 1 to 64, or none (one per core). */
export function parallelCompiles(text: string): { workers: number | null } | { error: string } {
  const typed = text.trim();
  if (!typed) return { workers: null };
  const value = Number(typed);
  if (!Number.isInteger(value) || value < 1 || value > 64) return { error: "Parallel compiles is a whole number from 1 to 64 (empty: one per core)" };
  return { workers: value };
}
