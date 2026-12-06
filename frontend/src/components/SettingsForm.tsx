import type { ProgramSetting } from "../protocol";
import { envValue, flagWord, settingGroups, withEnv } from "../runform";

const CODES = ""; // a setting left as the program's own code has it: its variable isn't given

/** A program's settings as a form (the run bar's Settings): what the program says it reads
 * from its run's environment, each under its heading, with the value its own code has for it.
 * A box left empty (or "as the code has it") gives the run nothing, so the code's value
 * stands; anything else is written to the run's environment (`env`, the KEY=VALUE lines) as
 * that variable's line. */
export function SettingsForm(props: { settings: readonly ProgramSetting[]; env: string; onEnv: (env: string) => void }) {
  const { settings, env } = props;
  const set = (name: string, value: string) => props.onEnv(withEnv(env, name, value === CODES ? null : value));
  return (
    <div className="settings-form" data-testid="settings-form">
      {settingGroups(settings).map(({ group, settings: listed }) => (
        <fieldset key={group} className="settings-group">
          {group && <legend>{group}</legend>}
          {listed.map((setting) => (
            <SettingBox key={setting.name} setting={setting} given={envValue(env, setting.name)} onSet={(value) => set(setting.name, value)} />
          ))}
        </fieldset>
      ))}
    </div>
  );
}

function SettingBox(props: { setting: ProgramSetting; given: string | null; onSet: (value: string) => void }) {
  const { setting, given } = props;
  const label = setting.label || setting.name;
  const own = setting.value === "" ? "nothing" : setting.value;
  const title = `${setting.name}${setting.about ? `: ${setting.about}` : ""}\nThe code's own: ${own}`;
  const id = `setting-${setting.name}`;
  let box;
  if (setting.kind === "flag") {
    const word = given === null ? CODES : flagWord(given) || given;
    box = (
      <select value={word} onChange={(e) => props.onSet(e.target.value)} data-testid={id} aria-label={label}>
        <option value={CODES}>as the code has it ({own})</option>
        <option value="on">on</option>
        <option value="off">off</option>
        {word !== CODES && word !== "on" && word !== "off" && <option value={word}>{word}</option>}
      </select>
    );
  } else if (setting.kind === "choice") {
    const choices = setting.choices ?? [];
    box = (
      <select value={given ?? CODES} onChange={(e) => props.onSet(e.target.value)} data-testid={id} aria-label={label}>
        <option value={CODES}>as the code has it ({own})</option>
        {choices.map((choice) => (
          <option key={choice} value={choice}>
            {choice}
          </option>
        ))}
        {given !== null && given !== CODES && !choices.includes(given) && <option value={given}>{given} (not one it lists)</option>}
      </select>
    );
  } else {
    box = (
      <input
        value={given ?? ""}
        onChange={(e) => props.onSet(e.target.value)}
        placeholder={setting.value}
        inputMode={setting.kind === "number" ? "decimal" : undefined}
        spellCheck={false}
        data-testid={id}
        aria-label={`${label} (empty: the code's own, ${own})`}
      />
    );
  }
  return (
    <label className={`setting${given !== null ? " given" : ""}`} title={title}>
      <span>{label}</span>
      {box}
    </label>
  );
}
