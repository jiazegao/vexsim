import { useEffect, useState } from "react";
import { api } from "../api";
import type { PreferencesInfo } from "../protocol";
import type { Settings, SettingKey } from "../toolchain";
import { changedFrom, draftOf, emptySettings, FIELDS, shownValue, STEPS } from "../toolchain";

/** This computer's settings for builds and runs, read from the server, and the card's draft
 * of them. */
export function usePreferences() {
  const [info, setInfo] = useState<PreferencesInfo | null>(null);
  const [draft, setDraft] = useState<Settings>(emptySettings);
  const [notice, setNotice] = useState<{ bad: boolean; text: string } | null>(null);
  const [saving, setSaving] = useState(false);
  useEffect(() => {
    api
      .preferences()
      .then((found) => {
        setInfo(found);
        setDraft(draftOf(found));
      })
      .catch((error: Error) => setNotice({ bad: true, text: `Couldn't read them: ${error.message}` }));
  }, []);
  const set = (key: SettingKey, value: string) => {
    setDraft((current) => ({ ...current, [key]: value }));
    setNotice(null); // (it was about the draft before this change)
  };
  const save = async () => {
    setSaving(true);
    try {
      const answer = await api.savePreferences(draft);
      setInfo(answer);
      if (answer.problem) {
        setNotice({ bad: true, text: `Not saved: ${answer.problem}` }); // (the draft stays, to put right)
        return;
      }
      setDraft(draftOf(answer));
      setNotice({ bad: false, text: "Saved: the builds, runs and jobs started from now on use them." });
    } catch (error) {
      setNotice({ bad: true, text: `Not saved: ${(error as Error).message}` });
    } finally {
      setSaving(false);
    }
  };
  const revert = () => {
    if (info) setDraft(draftOf(info));
    setNotice(null);
  };
  return { info, draft, set, save, revert, saving, notice };
}

/** The Build page's Toolchain card: the compiler, LemLib's source and version, the physics step
 * and the PROS CLI. They're this computer's, kept for every folder vexsim opens; each is the
 * environment variable beside it, and one set before vexsim started wins (shown as it is). */
export function Toolchain(props: { preferences: ReturnType<typeof usePreferences> }) {
  const { info, draft, set, save, revert, saving, notice } = props.preferences;
  const changed = info !== null && changedFrom(info, draft);
  return (
    <section className="card" data-testid="toolchain">
      <h2>Toolchain</h2>
      <p className="muted">
        This computer's settings for building and running robot code, the same for every folder vexsim opens{info ? ` (kept in ${info.file})` : ""}. Each is the environment variable beside it: one set before vexsim started is used instead, and
        shows here as it is.
      </p>
      {info && (
        <div className="toolchain">
          {FIELDS.map((field) => {
            const { value, setBy } = shownValue(info, draft, field.key);
            const variable = info.variables[field.key] ?? "";
            return (
              <label key={field.key} className="toolchain-row" title={field.hint}>
                <span className="toolchain-label">{field.label}</span>
                {field.key === "step" ? (
                  <select value={value} disabled={!!setBy} onChange={(e) => set("step", e.target.value)} data-testid={`pref-${field.key}`}>
                    {STEPS.map(([step, words]) => (
                      <option key={step} value={step}>
                        {words}
                      </option>
                    ))}
                    {setBy && !STEPS.some(([step]) => step === value) && <option value={value}>{value}</option>}
                  </select>
                ) : (
                  <input className="wide" value={value} placeholder={field.empty} readOnly={!!setBy} onChange={(e) => set(field.key, e.target.value)} spellCheck={false} data-testid={`pref-${field.key}`} />
                )}
                <span className="muted small" data-testid={`pref-${field.key}-by`}>
                  {setBy ? `set by ${setBy}` : variable}
                </span>
              </label>
            );
          })}
        </div>
      )}
      <div className="actions">
        <button type="button" className="primary" onClick={save} disabled={!changed || saving} data-testid="pref-save">
          {saving ? "Saving…" : "Save"}
        </button>
        <button type="button" onClick={revert} disabled={!changed || saving} title="Back to what's saved">
          Revert
        </button>
      </div>
      {notice && (
        <p className={`small${notice.bad ? " bad" : ""}`} role={notice.bad ? "alert" : "status"} data-testid="pref-notice">
          {notice.text}
        </p>
      )}
    </section>
  );
}
