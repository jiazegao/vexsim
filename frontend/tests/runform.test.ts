import { describe, expect, it } from "vitest";
import type { ProgramSetting, RunConfiguration, Sweep, WorkspaceItem } from "../src/protocol";
import { NO_CPU } from "../src/cpu";
import { cpuAsked, emptyForm, envValue, flagWord, following as followingFrom, formToRun, formToSpec, logsToFollow, oldNamesText, reconcile, routineRenamed, runLength, runsToRename, sameRun, settingGroups, settingsGiven, specToForm, sweepsToRename, withCpu, withEnv, withProgram } from "../src/runform";

function item(kind: WorkspaceItem["kind"], path: string, problem = ""): WorkspaceItem {
  return { kind, path, name: path, detail: "", problem };
}

describe("the run form", () => {
  it("follows a routine saved under another name, in its own project: the one picked, and the environment's", () => {
    const was = { routine: "robot::rightSide", name: "Right side" };
    const now = { routine: "robot::rightFar", name: "Right far" };
    const form = { ...emptyForm(), program: "robots/a", routine: "robot::rightSide", env: "KP=1\nFBLIB_AUTON=Right side", config: "Right" };
    expect(routineRenamed(form, "robots/a", was, now)).toEqual({ ...form, routine: "robot::rightFar", env: "KP=1\nFBLIB_AUTON=Right far" });
    expect(routineRenamed({ ...form, routine: "Right side" }, "robots/a", was, now).routine).toBe("Right far"); // (a run may name it by either)
    expect(routineRenamed(form, "robots/b", was, now)).toBe(form); // another project's of the same name
    const other = { ...form, routine: "robot::leftSide", env: "FBLIB_AUTON=Left side" };
    expect(routineRenamed(other, "robots/a", was, now)).toBe(other);
  });

  it("needs a robot", () => {
    expect(formToSpec(emptyForm())).toEqual({ error: "Pick a robot" });
  });

  it("preserves a motor rules override across saved runs", () => {
    const spec = { robot: "bot.yaml", rules: "pinnacle" as const };
    expect(formToSpec(specToForm(spec))).toMatchObject({ spec });
    expect(sameRun(specToForm(spec), { ...spec, rules: "override" })).toBe(false);
  });

  it("turns into a run spec, and back", () => {
    const form = {
      ...emptyForm(),
      robot: "robots/bot.yaml",
      program: "src/auton.py",
      mode: "driver" as const,
      x: " -12 ",
      y: "3.5",
      heading: "90",
      seed: "4",
      env: "VEXSIM_AUTON=Left 40\n\n  X = 1=2  \n",
    };
    const result = formToSpec(form);
    expect(result).toEqual({
      spec: {
        robot: "robots/bot.yaml",
        program: "src/auton.py",
        routine: null,
        field: null,
        mode: "driver",
        start: [-12, 3.5, 90],
        seed: 4,
        noise: null,
        input: null,
        follow: null,
        env: { VEXSIM_AUTON: "Left 40", X: " 1=2" },
        busy_timeout: 5,
      },
    });
    if (!("spec" in result)) throw new Error("no spec");
    const again = specToForm(result.spec);
    expect(formToSpec(again)).toEqual(result);
  });

  it("picks a PROS project's routine, which goes with its program", () => {
    const form = { ...emptyForm(), robot: "bot.yaml", program: "pros/1239e", routine: "right30" };
    const result = formToSpec(form);
    if (!("spec" in result)) throw new Error(result.error);
    expect(result.spec.routine).toBe("right30");
    expect(specToForm(result.spec).routine).toBe("right30");
    expect(sameRun(form, result.spec)).toBe(true);
    expect(sameRun({ ...form, routine: "" }, result.spec)).toBe(false); // as the project picks
    const none = formToSpec({ ...form, program: "" }); // no program, no routine
    expect("spec" in none && none.spec.routine).toBe(null);
  });

  it("follows a log, or any log a saved run is given", () => {
    const form = { ...emptyForm(), robot: "bot.yaml", program: "tank.py" };
    const spec = (f: typeof form) => {
      const result = formToSpec(f);
      if (!("spec" in result)) throw new Error(result.error);
      return result.spec;
    };
    expect(spec(form).follow).toBeNull();
    expect(spec({ ...form, sticks: "arcade", curve: "15, 20, 1.05" }).follow).toBeNull(); // not following
    const following = { ...form, follow: "logs/mcl_log1.1239e", following: true, sticks: "arcade" as const, curve: "15, 20, 1.05" };
    expect(spec(following).follow).toEqual({ log: "logs/mcl_log1.1239e", sticks: "arcade", curve: [15, 20, 1.05] });
    const template = { robot: "bot.yaml", program: "tank.py", follow: { curve: [15, 20, 1.05] as [number, number, number] } };
    const filled = specToForm(template, "Replay");
    expect([filled.following, filled.follow, filled.sticks, filled.curve]).toEqual([true, "", "tank", "15, 20, 1.05"]);
    expect(spec(filled).follow).toEqual({ log: null, sticks: "tank", curve: [15, 20, 1.05] });
    expect(sameRun(filled, template)).toBe(true);
    expect(sameRun({ ...filled, follow: "logs/mcl_log1.1239e" }, template)).toBe(false);
    expect(formToSpec({ ...following, curve: "15, 20" })).toEqual({ error: "The drive curve is three numbers: deadband, min output, curve (15, 20, 1.05)" });
    // a log that's gone from the workspace is let go of
    expect(reconcile(following, [item("robot", "bot.yaml"), item("program", "tank.py")]).follow).toBe("");
    expect(reconcile(following, [item("robot", "bot.yaml"), item("mcllog", "logs/mcl_log1.1239e")]).follow).toBe("logs/mcl_log1.1239e");
  });

  it("follows a robot log as it follows an MCL log, from where the log starts", () => {
    const items = [
      item("robot", "bot.yaml"),
      { ...item("robotlog", "card/vexsim_0001_left_40.csv"), detail: "robot log: Left 40", followable: true },
      { ...item("robotlog", "cal/push.csv"), detail: "calibration log: push, run 1", followable: false },
      { ...item("robotlog", "logs/routine.csv"), detail: "robot log" }, // (said by a server from before)
      { ...item("mcllog", "logs/mcl_log1.1239e"), followable: true },
    ];
    // the logs a run can follow: those with a pose their code logged, as the server says (a
    // calibration program's logs none, nor does the quick fit's routine)
    const logs = logsToFollow(items);
    expect(logs.robot.map((i) => i.path)).toEqual(["card/vexsim_0001_left_40.csv"]);
    expect(logs.mcl.map((i) => i.path)).toEqual(["logs/mcl_log1.1239e"]);
    // picked: the run follows it from its start, with no scripted input (it can't take both)
    const form = { ...emptyForm(), robot: "bot.yaml", program: "tank.py", input: "in.csv", x: "12" };
    const next = followingFrom(form, "card/vexsim_0001_left_40.csv", [-60, 0.004, 359.999]);
    expect(next).toEqual({ ...form, input: "", follow: "card/vexsim_0001_left_40.csv", following: true, x: "-60", y: "0", heading: "360" });
    // and kept when the workspace is listed again (as an MCL log is), not let go of
    expect(reconcile(next, items).follow).toBe("card/vexsim_0001_left_40.csv");
    expect(reconcile(next, [item("robot", "bot.yaml")]).follow).toBe("");
  });

  it("lasts as long as asked, or gives up on its program, as vexsim run --seconds and --max-seconds do", () => {
    const form = { ...emptyForm(), robot: "bot.yaml" };
    expect(runLength(form)).toEqual({ seconds: null, max_seconds: null }); // to its end; never
    expect(runLength({ ...form, seconds: " 15 ", maxSeconds: "180" })).toEqual({ seconds: 15, max_seconds: 180 });
    expect(runLength({ ...form, seconds: "0" })).toEqual({ error: "Stop at is a time after the start: more than 0 s" });
    expect(runLength({ ...form, maxSeconds: "soon" })).toEqual({ error: "Give up after must be a number" });
    // the session's, not the run's: no saved run keeps it, nor does a run's spec
    const filled = { ...form, seconds: "15" };
    const result = formToSpec(filled);
    if (!("spec" in result)) throw new Error(result.error);
    expect(sameRun(filled, result.spec)).toBe(true);
    expect(specToForm(result.spec).seconds).toBe("");
  });

  it("starts a run with its length, whichever way it's started from the form", () => {
    const form = { ...emptyForm(), robot: "bot.yaml", seconds: "1.5", maxSeconds: "30" };
    const spec = formToSpec(form);
    if (!("spec" in spec)) throw new Error(spec.error);
    expect(formToRun(form)).toEqual({ spec: spec.spec, length: { seconds: 1.5, max_seconds: 30 } });
    expect(formToRun({ ...form, seconds: "", maxSeconds: "" })).toEqual({ spec: spec.spec, length: { seconds: null, max_seconds: null } });
    // what's wrong with either, the spec's first
    expect(formToRun({ ...form, maxSeconds: "-1" })).toEqual({ error: "Give up after is a time after the start: more than 0 s" });
    expect(formToRun({ ...form, x: "", seconds: "0" })).toEqual({ error: "Start x must be a number" });
    expect(formToRun({ ...form, robot: "" })).toEqual({ error: "Pick a robot" });
  });

  it("starts the battery as charged as asked, as vexsim run --battery does", () => {
    const form = { ...emptyForm(), robot: "bot.yaml" };
    const spec = (f: typeof form) => {
      const result = formToSpec(f);
      if (!("spec" in result)) throw new Error(result.error);
      return result.spec;
    };
    expect(spec(form).battery_soc).toBeUndefined(); // full, as a run starts unless it's told
    expect(spec({ ...form, battery: "" }).battery_soc).toBeUndefined();
    const sixty = spec({ ...form, battery: "60" });
    expect(sixty.battery_soc).toBe(0.6);
    expect(specToForm(sixty).battery).toBe("60");
    expect(sameRun({ ...form, battery: "60" }, sixty)).toBe(true);
    expect(sameRun(form, sixty)).toBe(false); // a saved run keeps it: picked again, it's that run
    expect(sameRun(form, { robot: "bot.yaml", battery_soc: 1 })).toBe(true);
    expect(formToSpec({ ...form, battery: "120" })).toEqual({ error: "Battery charge is a percent: 0 to 100" });
    expect(formToSpec({ ...form, battery: "full" })).toEqual({ error: "Battery charge must be a number" });
  });

  it("starts the motors as hot as asked, as vexsim run --motor-temp does", () => {
    const form = { ...emptyForm(), robot: "bot.yaml" };
    expect(formToSpec(form)).not.toHaveProperty("spec.motor_temp_c");
    expect(formToSpec({ ...form, motorTemp: " 45 " })).toMatchObject({ spec: { motor_temp_c: 45 } });
    expect(formToSpec({ ...form, motorTemp: "0" })).toMatchObject({ spec: { motor_temp_c: 0 } });
    expect(formToSpec({ ...form, motorTemp: "warm" })).toEqual({ error: "The motors' temperature must be a number" });
    const saved = { robot: "bot.yaml", motor_temp_c: 45 };
    expect(specToForm(saved).motorTemp).toBe("45");
    expect([sameRun(specToForm(saved), saved), sameRun({ ...specToForm(saved), motorTemp: "" }, saved)]).toEqual([true, false]);
  });

  it("has its code's CPU time measured, or charged with a recording's, as vexsim run --cpu does", () => {
    const form = { ...emptyForm(), robot: "bot.yaml", program: "pros/a" };
    const charge = { mode: "charge" as const, costs: ".vexsim/runs/1/cpu.json", factor: 35 };
    expect(formToSpec(form)).not.toHaveProperty("spec.cpu");
    expect(formToSpec({ ...form, cpu: { ...NO_CPU, mode: "charge" } })).toEqual({ error: "Pick the CPU costs to charge: a run that was measured, or a file of them" });
    const saved = { robot: "bot.yaml", program: "pros/a", cpu: charge };
    expect(formToSpec(specToForm(saved))).toMatchObject({ spec: saved });
    expect(sameRun(specToForm(saved), saved)).toBe(true);
    expect(sameRun(specToForm(saved), { ...saved, cpu: { ...charge, factor: 25 } })).toBe(false);
    expect(sameRun(specToForm({ robot: "bot.yaml" }), { robot: "bot.yaml", cpu: null })).toBe(true);
  });

  it("reads a run saved while measuring was a variable of its environment, and changes it there", () => {
    const saved = { robot: "bot.yaml", program: "pros/a", env: { VEXSIM_CPU: "measure", KP: "1" } };
    const form = specToForm(saved);
    expect(cpuAsked(form)).toEqual({ ...NO_CPU, mode: "measure" });
    expect(sameRun(form, saved)).toBe(true); // (as it was saved, until something is picked)
    const off = withCpu(form, NO_CPU);
    expect([cpuAsked(off), off.env]).toEqual([NO_CPU, "KP=1"]);
    const slower = withCpu(form, { ...cpuAsked(form), factor: "30" });
    expect(formToSpec(slower)).toMatchObject({ spec: { cpu: { mode: "measure", factor: 30 }, env: { KP: "1" } } });
  });

  it("lets go of what was the last program's when another is picked", () => {
    const form = { ...emptyForm(), program: "pros/a", routine: "left40", cpu: { ...NO_CPU, mode: "measure" as const } };
    expect(withProgram(form, "pros/a", true)).toBe(form); // (the same one again)
    expect(withProgram(form, "pros/b", true)).toEqual({ ...form, program: "pros/b", routine: "" });
    const charged = { ...form, cpu: { ...NO_CPU, mode: "charge" as const, costs: ".vexsim/runs/1/cpu.json" } };
    expect(withProgram(charged, "pros/b", true).cpu).toEqual(NO_CPU); // (one program's costs are no other's)
    expect(withProgram(form, "still.py", false)).toEqual({ ...form, program: "still.py", routine: "", cpu: NO_CPU }); // (only a PROS project's is timed)
  });

  it("says what's wrong with what was typed", () => {
    const form = { ...emptyForm(), robot: "bot.yaml" };
    expect(formToSpec({ ...form, x: "" })).toEqual({ error: "Start x must be a number" });
    expect(formToSpec({ ...form, heading: "north" })).toEqual({ error: "Heading must be a number" });
    expect(formToSpec({ ...form, seed: "1.5" })).toEqual({ error: "Seed must be a whole number" });
    expect(formToSpec({ ...form, env: "=1" })).toEqual({ error: 'environment lines are KEY=VALUE, not "=1"' });
    expect(formToSpec({ ...form, busy: "-1" })).toEqual({ error: "Busy timeout can't be negative" });
  });

  it("knows whether it still matches the configuration it was filled from", () => {
    const saved = { robot: "bot.yaml", program: "auton.py", start: [60, 0, 0] as [number, number, number], env: { B: "2", A: "1" } };
    const form = specToForm(saved, "Left");
    expect(form.config).toBe("Left");
    expect(sameRun(form, saved)).toBe(true);
    expect(sameRun({ ...form, x: "60.0", env: "A=1\nB=2" }, saved)).toBe(true); // the same run, written differently
    expect(sameRun({ ...form, seed: "3" }, saved)).toBe(false);
    expect(sameRun({ ...form, x: "oops" }, saved)).toBe(false);
  });

  it("forgets CPU costs and a session the workspace no longer has, but not a run's", () => {
    const items = [item("robot", "bot.yaml"), item("project", "pros/a"), item("cpucosts", "cpu.json"), item("calsession", "sessions/a")];
    const form = { ...emptyForm(), robot: "bot.yaml", program: "pros/a", cpu: { mode: "charge" as const, costs: "cpu.json", session: "sessions/a", factor: "" } };
    expect(reconcile(form, items).cpu).toEqual(form.cpu);
    expect(reconcile(form, items.slice(0, 2)).cpu).toEqual({ ...form.cpu, costs: "", session: "" });
    const kept = { ...form, cpu: { ...form.cpu, costs: ".vexsim/runs/1/cpu.json" } };
    expect(reconcile(kept, items.slice(0, 2)).cpu.costs).toBe(".vexsim/runs/1/cpu.json");
    expect(reconcile(form, items.slice(0, 1)).cpu).toEqual(NO_CPU); // its program is gone
  });

  it("forgets picks the workspace no longer has, and picks a working robot", () => {
    const items = [
      item("robot", "broken.yaml", "invalid robot config"),
      item("robot", "bot.yaml"),
      item("project", "pros"),
      item("field", "field.yaml"),
    ];
    const form = { ...emptyForm(), robot: "gone.yaml", program: "pros", field: "old.yaml", input: "in.csv" };
    expect(reconcile(form, items)).toEqual({ ...form, robot: "bot.yaml", field: "", input: "" });
    const kept = { ...emptyForm(), robot: "broken.yaml", field: "field.yaml" };
    expect(reconcile(kept, items)).toEqual(kept); // a pick that's there stays, even a broken one
  });
});

describe("a renamed routine's saved runs", () => {
  const OLD = { routine: "robot::rightSide", name: "Right side" };
  const NOW = { routine: "robot::rightFar", name: "Right far" };
  const run = (name: string, patch: Partial<RunConfiguration>): RunConfiguration => ({ name, robot: "r.yaml", program: "pros/bot", ...patch });

  it("are those of its project that start it by a name it had, each given the like of it", () => {
    const runs = [
      run("by its function", { routine: "robot::rightSide" }),
      run("by that alone", { routine: "rightSide" }),
      run("as it's listed", { routine: "Right side" }),
      run("by the environment", { env: { FBLIB_AUTON: "Right side", FBLIB_MCL: "off" }, program: "./pros/bot/" }),
      run("by both", { routine: "Right side", env: { FBLIB_AUTON: "Right side" } }),
      run("another project's", { routine: "Right side", program: "pros/other" }),
      run("another routine", { routine: "Left side", env: { FBLIB_AUTON: "Left side" } }),
      run("renamed already", { routine: "Right far", env: { FBLIB_AUTON: "Right far" } }),
      run("no program", { program: undefined, env: { FBLIB_AUTON: "Right side" } }),
    ];
    expect(runsToRename(runs, "pros/bot", [OLD], NOW)).toEqual([
      { name: "by its function", routine: "robot::rightFar", auton: null },
      { name: "by that alone", routine: "rightFar", auton: null },
      { name: "as it's listed", routine: "Right far", auton: null },
      { name: "by the environment", routine: null, auton: "Right far" },
      { name: "by both", routine: "Right far", auton: "Right far" },
    ]);
    expect(runsToRename(runs, "pros/bot", [], NOW)).toEqual([]);
  });

  it("go with the sweeps of its project's runs alone that vary FBLIB_AUTON over a name it had", () => {
    const runs = [run("Block", {}), run("Skills", { program: "./pros/bot" }), run("Theirs", { program: "pros/other" }), run("Tour", { program: "tour.py" })];
    const sweep = (name: string, its: string[], values: string[]): Sweep => ({ name, runs: its, vary: { FBLIB_AUTON: values, KP: ["8"] } });
    const sweeps = [
      sweep("both", ["Block", "Skills"], ["Right side", "Left side", "robot::rightSide"]),
      sweep("another project's", ["Theirs"], ["Right side"]),
      sweep("a project's each", ["Block", "Theirs"], ["Right side"]),
      sweep("not a project's", ["Tour"], ["Right side"]),
      sweep("runs that aren't there", ["Gone"], ["Right side"]),
      sweep("one that isn't there", ["Block", "Gone"], ["Right side"]),
      sweep("other routines", ["Block"], ["Left side", "Right far"]),
      { name: "something else", runs: ["Block"], vary: { KP: ["Right side"] } },
      { name: "nothing", runs: ["Block"] },
    ];
    expect(sweepsToRename(sweeps, runs, "pros/bot", [OLD], NOW)).toEqual([
      { name: "both", values: { "Right side": "Right far", "robot::rightSide": "robot::rightFar" } },
      { name: "one that isn't there", values: { "Right side": "Right far" } },
    ]);
    const named = (...names: string[]) => names.map((name) => ({ name }));
    expect(oldNamesText(named("A"), [])).toBe("A saved run still has its old name: A.");
    expect(oldNamesText([], named("S", "T"))).toBe("2 saved sweeps still have its old name: S, T.");
    expect(oldNamesText(named("A", "B"), named("S"))).toBe("2 saved runs and a saved sweep still have its old name: A, B; S.");
  });

  it("are told by every name it has had, but the one it has", () => {
    const first = { routine: "robot::right", name: "Right" };
    const runs = [run("a", { env: { FBLIB_AUTON: "Right" } }), run("b", { env: { FBLIB_AUTON: "Right side" } })];
    const found = (was: (typeof OLD)[], now: typeof OLD) => runsToRename(runs, "pros/bot", was, now).map((r) => [r.name, r.auton]);
    expect(found([first, OLD], NOW)).toEqual([["a", "Right far"], ["b", "Right far"]]); // prettier-ignore
    expect(found([OLD, first], OLD)).toEqual([["a", "Right side"]]); // (renamed back: b is right as it is)
    // its function kept its name: a run that starts it by that needs nothing
    expect(runsToRename([run("c", { routine: "robot::rightSide" })], "pros/bot", [OLD], { ...OLD, name: "Right far" })).toEqual([]);
  });
});

describe("a program's settings, in the run's environment", () => {
  const setting = (name: string, patch: Partial<ProgramSetting> = {}): ProgramSetting => ({ name, kind: "number", value: "10", label: "", group: "", about: "", choices: [], ...patch });

  it("reads what the environment gives a variable: its last line's", () => {
    const env = "FBLIB_AUTON=Left 5 pin AWP\n KP = 12\nnot a line\nKP=14\nEMPTY=";
    expect(envValue(env, "FBLIB_AUTON")).toBe("Left 5 pin AWP");
    expect(envValue(env, "KP")).toBe("14");
    expect(envValue(env, "EMPTY")).toBe("");
    expect(envValue(env, "KD")).toBeNull();
    expect(envValue("", "KP")).toBeNull();
  });

  it("gives a variable a value in its line's place, or on a new line, and takes it away", () => {
    const env = "A=1\nKP=12\n# as typed\nB=2";
    expect(withEnv(env, "KP", "14")).toBe("A=1\nKP=14\n# as typed\nB=2");
    expect(withEnv(env, "KD", "0.5")).toBe("A=1\nKP=12\n# as typed\nB=2\nKD=0.5");
    expect(withEnv(env, "KP", null)).toBe("A=1\n# as typed\nB=2");
    expect(withEnv(env, "KD", null)).toBe(env); // (wasn't given: as it was)
    expect(withEnv("", "KP", "12")).toBe("KP=12");
    expect(withEnv("A=1\n", "KP", "12")).toBe("A=1\nKP=12"); // (not after a blank last line)
    expect(withEnv("KP=1\nA=2\nKP=3", "KP", "5")).toBe("KP=5\nA=2"); // given twice: once now
    expect(withEnv("FBLIB_AUTON=Left 5 pin AWP", "FBLIB_AUTON", "Right 5 pin AWP")).toBe("FBLIB_AUTON=Right 5 pin AWP");
    // what the form writes is what a run reads
    const form = { ...emptyForm(), robot: "r.yaml", env: withEnv("A=1", "KP", "12") };
    expect((formToSpec(form) as { spec: { env: Record<string, string> } }).spec.env).toEqual({ A: "1", KP: "12" });
  });

  it("puts settings under their headings, in the order the program said them", () => {
    const settings = [setting("KP", { group: "Drive PID" }), setting("PARTICLES", { group: "MCL" }), setting("NOTE"), setting("KD", { group: "Drive PID" })];
    expect(settingGroups(settings).map((g) => [g.group, g.settings.map((s) => s.name)])).toEqual([
      ["", ["NOTE"]],
      ["Drive PID", ["KP", "KD"]],
      ["MCL", ["PARTICLES"]],
    ]);
    expect(settingGroups([])).toEqual([]);
    expect(settingsGiven(settings, "KD=0.5\nOTHER=1").map((s) => s.name)).toEqual(["KD"]);
  });

  it("takes a switch's value in any of the words that say it", () => {
    expect(["1", "true", "ON", " yes "].map(flagWord)).toEqual(["on", "on", "on", "on"]);
    expect(["0", "False", "off", "no"].map(flagWord)).toEqual(["off", "off", "off", "off"]);
    expect(flagWord("maybe")).toBe("");
  });
});
