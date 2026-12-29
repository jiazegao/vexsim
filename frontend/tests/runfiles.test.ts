import { describe, expect, it, vi } from "vitest";
import type { RunFile, RunRecord } from "../src/protocol";
import type { RunFileActions } from "../src/runfiles";
import { fileAbout, fileActions, fileSections, fileSize, filesNote, isRunFile, runFileLabel } from "../src/runfiles";
import { emptyForm, formToSpec, reconcile, sameRun, settingsFile, settingsFileName, specToForm } from "../src/runform";

const ID = "20261207-101500-ab12";

/** One of a run's files; a log plays and is followed unless `how` says otherwise. */
function file(name: string, kind: RunFile["kind"], detail = "", size = 1234, how: { plays?: boolean; followable?: boolean } = {}): RunFile {
  const log = kind !== "other";
  return { name, path: `.vexsim/runs/${ID}/${name}`, kind, detail, size, plays: how.plays ?? log, followable: how.followable ?? log };
}

function record(sd: string | null = null): RunRecord {
  return {
    id: ID,
    name: "1239E six-bar on FBLib: L_5P",
    created: 0,
    spec: { robot: "robot.yaml", sd },
    command: "vexsim run robot.yaml",
    mode: "autonomous",
    robot: "1239E six-bar (CAD)",
    field: "field",
    duration: 15,
    ended: "finished",
    message: null,
    pose_error: null,
    samples: 300,
  };
}

function actions(): RunFileActions & { calls: string[] } {
  const calls: string[] = [];
  return {
    calls,
    play: vi.fn((f: RunFile, run: RunRecord) => calls.push(`play ${f.path} on ${run.spec.robot}`)),
    follow: vi.fn(async (f: RunFile, run: RunRecord) => void calls.push(`follow ${f.path} on ${run.spec.robot}`)),
    fit: vi.fn((f: RunFile, run: RunRecord) => calls.push(`fit ${f.path} on ${run.spec.robot}`)),
    check: vi.fn((f: RunFile, run: RunRecord) => calls.push(`check ${f.path} on ${run.spec.robot}`)),
    charge: vi.fn((f: RunFile, run: RunRecord) => calls.push(`charge ${f.path} on ${run.spec.robot}`)),
  };
}

describe("a run's files", () => {
  it("knows a run's file by its path, and names it with the run it's from", () => {
    const path = `.vexsim/runs/${ID}/sd/mcl_log1.1239e`;
    expect(isRunFile(path)).toBe(true);
    expect(isRunFile("logs/mcl_log1.1239e")).toBe(false);
    const sameDay = new Date(2026, 11, 7, 18, 0, 0).getTime();
    expect(runFileLabel(path, sameDay)).toMatch(/^mcl_log1\.1239e \(the run at 10:15:00( AM)?\)$/);
    expect(runFileLabel("logs/mcl_log1.1239e")).toBe("logs/mcl_log1.1239e"); // any other path as it is
    expect(runFileLabel(".vexsim/runs/not-a-run/x.csv")).toBe(".vexsim/runs/not-a-run/x.csv");
  });

  it("says a file's size as people do", () => {
    expect(fileSize(0)).toBe("0 bytes");
    expect(fileSize(999)).toBe("999 bytes");
    expect(fileSize(1234)).toBe("1.2 KB");
    expect(fileSize(45_678)).toBe("46 KB");
    expect(fileSize(2_500_000)).toBe("2.5 MB");
  });

  it("offers a routine's log to the autonomous check: with a pose its code logged, of a project's own autonomous", () => {
    const run = { ...record(), spec: { robot: "robot.yaml", program: "projects/left", routine: "left40" } };
    const log = file("sd/vexsim_0001_left_40.csv", "robotlog", "robot log: Left 40");
    const act = actions();
    const offered = (r: RunRecord, f: RunFile) => fileActions(r, f, act).find((a) => a.testid === `check-${f.name}`);
    expect(offered(run, log)?.label).toBe("Autonomous check");
    offered(run, log)?.run?.();
    expect(act.calls).toEqual([`check ${log.path} on robot.yaml`]);
    // (as fileActions orders them: after the quick fit, before the download)
    expect(fileActions(run, log, act).map((a) => a.label)).toEqual(["Play on the field", "Follow it", "Quick fit", "Autonomous check", "Download"]);
    const push = file("sd/vexsim_0002_push.csv", "robotlog", "calibration log: push, run 2");
    const sensors = file("robot_log.csv", "robotlog", "robot log: left in vexsim", 1234, { plays: false, followable: false });
    for (const other of [push, sensors, file("sd/mcl_log1.1239e", "mcllog")]) expect(offered(run, other)).toBeUndefined();
    for (const spec of [{ program: "tour.py" }, { program: null }, { route: "projects/left/routes/a.yaml" }]) {
      expect(offered({ ...run, spec: { ...run.spec, ...spec } }, log)).toBeUndefined();
    }
    expect(offered({ ...run, mode: "driver" }, log)).toBeUndefined();
  });

  it("offers a log to play, follow and download, a robot log to fit too, any other file to download", () => {
    const run = record();
    const act = actions();
    const mcl = file("sd/mcl_log1.1239e", "mcllog", "MCL log: 4 sensors, starts at (60.0, 0.0)");
    const robot = file("sd/vexsim_0001_left_40.csv", "robotlog", "robot log: Left 40");
    const other = file("sd/PIDValues.1239e", "other");
    expect(fileActions(run, mcl, act).map((a) => a.label)).toEqual(["Play on the field", "Follow it", "Download"]);
    expect(fileActions(run, robot, act).map((a) => a.label)).toEqual(["Play on the field", "Follow it", "Quick fit", "Download"]);
    expect(fileActions(run, other, act).map((a) => a.label)).toEqual(["Download"]);
    expect(fileActions(run, robot, act).map((a) => a.testid)).toEqual([
      "play-sd/vexsim_0001_left_40.csv",
      "follow-sd/vexsim_0001_left_40.csv",
      "fit-sd/vexsim_0001_left_40.csv",
      "download-sd/vexsim_0001_left_40.csv",
    ]);
    // each does what the page does with that file, by its path in the workspace, with the run's robot
    for (const action of fileActions(run, robot, act).slice(0, 3)) void action.run?.();
    expect(act.calls).toEqual([`play ${robot.path} on robot.yaml`, `follow ${robot.path} on robot.yaml`, `fit ${robot.path} on robot.yaml`]);
  });

  it("offers what a run was measured at to charge another with", () => {
    const run = record();
    const act = actions();
    const costs = file("cpu.json", "cpucosts", "CPU costs of 1239e_six_bar", 60_000, { plays: false, followable: false });
    expect(fileActions(run, costs, act).map((a) => a.label)).toEqual(["Charge a run with it", "Download"]);
    void fileActions(run, costs, act)[0].run?.();
    expect(act.calls).toEqual([`charge ${costs.path} on robot.yaml`]);
    expect(fileAbout(costs)).toBe("CPU costs of 1239e_six_bar, 60 KB");
  });

  it("offers a robot log with no path to play only to fit and download, and one from a spot not to follow", () => {
    const run = record();
    const act = actions();
    const sensors = file("robot_log.csv", "robotlog", "robot log: tour in vexsim", 1234, { plays: false, followable: false });
    const spot = file("sd/vexsim_0002_push.csv", "robotlog", "calibration log: push", 1234, { plays: true, followable: false });
    expect(fileActions(run, sensors, act).map((a) => a.label)).toEqual(["Quick fit", "Download"]);
    expect(fileActions(run, spot, act).map((a) => a.label)).toEqual(["Play on the field", "Quick fit", "Download"]);
  });

  it("lists each file under its name: what it is, and its size", () => {
    const files = [file("sd/mcl_log1.1239e", "mcllog", "MCL log: 4 sensors, starts at (60.0, 0.0)", 120_000), file("sd/logs/notes.txt", "other", "", 12), file("robot_log.csv", "robotlog", "", 1234, { plays: false, followable: false })];
    expect(fileAbout(files[0])).toBe("MCL log: 4 sensors, starts at (60.0, 0.0), 120 KB");
    expect(fileAbout(files[1])).toBe("12 bytes");
    expect(fileAbout(files[2])).toBe("robot log, 1.2 KB"); // (what it is, when the list says nothing more)
    const sections = fileSections(record(), files, actions());
    expect(sections.map((s) => s.heading)).toEqual(["mcl_log1.1239e", "logs/notes.txt", "robot_log.csv"]);
    expect(sections.map((s) => s.actions.length)).toEqual([3, 1, 2]);
  });

  it("says where a run's card was when it was a folder of the workspace's", () => {
    expect(filesNote(record())).toBeNull();
    expect(filesNote(record("card"))).toBe("Its SD card was the folder card: what its code wrote is there, in the workspace.");
  });

  it("keeps a run's file as the log to follow, which the workspace's list doesn't have", () => {
    const form = { ...emptyForm(), robot: "bot.yaml", follow: `.vexsim/runs/${ID}/sd/mcl_log1.1239e`, following: true };
    const items = [{ kind: "robot" as const, path: "bot.yaml", name: "bot", detail: "", problem: "" }];
    expect(reconcile(form, items).follow).toBe(form.follow);
    expect(reconcile({ ...form, follow: "logs/gone.1239e" }, items).follow).toBe("");
  });
});

describe("a folder for the SD card, in the run form", () => {
  const form = { ...emptyForm(), robot: "bot.yaml", program: "pros/1239e", sd: " card/1239e " };
  const spec = (f: typeof form) => {
    const result = formToSpec(f);
    if (!("spec" in result)) throw new Error(result.error);
    return result.spec;
  };

  it("names the folder in the run, and none for a fresh card each run", () => {
    expect(spec(form).sd).toBe("card/1239e");
    expect("sd" in spec({ ...form, sd: "  " })).toBe(false); // as a run with no card folder has always been
  });

  it("keeps a saved run's folder when it's picked, run and saved again", () => {
    const saved = { robot: "bot.yaml", program: "pros/1239e", sd: "card/1239e" };
    const filled = specToForm(saved, "Left 40, its card kept");
    expect(filled.sd).toBe("card/1239e");
    expect(sameRun(filled, saved)).toBe(true);
    expect(spec(filled)).toMatchObject(saved); // what runs, and what's saved again
    expect(sameRun({ ...filled, sd: "" }, saved)).toBe(false); // changed: a fresh card
    expect(sameRun({ ...filled, sd: "other" }, saved)).toBe(false);
    expect(sameRun(specToForm({ robot: "bot.yaml" }), { robot: "bot.yaml", sd: null })).toBe(true);
  });

  it("keeps the folder as typed when the workspace changes: the run checks it", () => {
    const items = [{ kind: "robot" as const, path: "bot.yaml", name: "bot", detail: "", problem: "" }];
    expect(reconcile(form, items).sd).toBe(form.sd);
  });
});

describe("a program's settings as a file", () => {
  it("is what `vexsim run --settings` writes: each setting with its code's value", () => {
    const settings = [
      { name: "KP", kind: "number" as const, value: "2.5", label: "", group: "Drive", about: "volts per inch", choices: [] },
      { name: "SIDE", kind: "choice" as const, value: "left", label: "Side", group: "", about: "", choices: ["left", "right"] },
    ];
    const text = settingsFile(settings);
    expect(JSON.parse(text)).toEqual({ settings });
    expect(text.startsWith('{\n "settings": [\n  {\n   "name": "KP",')).toBe(true); // (laid out as the command does)
    expect(text.endsWith("}\n")).toBe(true);
    expect(settingsFile([])).toBe('{\n "settings": []\n}\n');
  });

  it("is named for the program as the workspace's list names it: a project opened as the workspace by its folder", () => {
    const item = (kind: "program" | "project", path: string, name: string) => ({ kind, path, name, detail: "", problem: "" });
    const items = [item("project", ".", "1239e_six_bar_fblib"), item("program", "examples/programs/tour.py", "tour.py")];
    expect(settingsFileName(".", items)).toBe("1239e_six_bar_fblib-settings.json"); // (not ".-settings.json")
    expect(settingsFileName("examples/programs/tour.py", items)).toBe("tour-settings.json");
    expect(settingsFileName("pros/left_side", [])).toBe("left_side-settings.json"); // (not listed yet)
    expect(settingsFileName(".", [])).toBe("program-settings.json");
  });
});
