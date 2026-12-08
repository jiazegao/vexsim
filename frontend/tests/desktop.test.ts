import { describe, expect, it } from "vitest";
import { afterInstall, editorName, folderRows, keptNote, listing, menuShown, shortcutsChanged, stopQuestion, unsavedReason } from "../src/desktop";
import type { Folders, Shortcuts } from "../src/protocol";

const LINUX: Shortcuts = {
  folder: "/home/me/team",
  places: [{ label: "applications menu", path: "/home/me/.local/share/applications/vexsim-team-1a2b3c.desktop", made: false }],
  changed: [],
  problem: null,
};

describe("the app's menu", () => {
  it("offers what where the app is allows", () => {
    const tab = { stops_when_closed: false };
    expect(menuShown(tab, null, LINUX)).toEqual({ openFolder: true, shortcuts: true, vscode: true, stop: true });
    // a window of its own stops when it's closed: nothing to stop by hand
    expect(menuShown({ stops_when_closed: true }, null, LINUX).stop).toBe(false);
    // inside VS Code: the panel is its folder's, and the extension is there
    expect(menuShown({ stops_when_closed: true }, "vscode", LINUX)).toEqual({ openFolder: false, shortcuts: true, vscode: false, stop: false });
    // before the server has said: no Stop, no shortcuts
    expect(menuShown(null, null, null)).toEqual({ openFolder: true, shortcuts: false, vscode: true, stop: false });
    // a computer with nowhere for shortcuts
    const nowhere = { ...LINUX, places: [], problem: "Windows didn't say where its Start menu and desktop are" };
    expect(menuShown(tab, null, nowhere).shortcuts).toBe(false);
  });

  it("asks before stopping, naming the files whose changes aren't saved", () => {
    const after = "To use it again, start it again: vexsim ui, or a shortcut.";
    expect(stopQuestion([])).toBe(`Stop vexsim? A run or a job that's going stops too. ${after}`);
    expect(stopQuestion(["bot.yaml"])).toBe(`Stop vexsim? A run or a job that's going stops too. bot.yaml has changes not saved: they're lost. ${after}`);
    expect(stopQuestion(["bot.yaml", "routes/left.yaml"])).toBe(
      `Stop vexsim? A run or a job that's going stops too. bot.yaml and routes/left.yaml have changes not saved: they're lost. ${after}`,
    );
  });
});

describe("Open folder", () => {
  it("offers the folders vexsim was started on and those inside this one, the one open marked", () => {
    const folders: Folders = {
      folder: "/home/me/team/fblib",
      recent: [
        { path: "/home/me/team", name: "team" },
        { path: "/home/me/team/fblib", name: "fblib", detail: "" },
      ],
      inside: [{ path: "/home/me/team/fblib/sim/x", name: "sim/x", detail: "Folder, with its own saved runs" }],
      busy: null,
    };
    const rows = folderRows(folders);
    expect(rows.recent).toEqual([
      { path: "/home/me/team", name: "team", detail: "", open: false },
      { path: "/home/me/team/fblib", name: "fblib", detail: "", open: true },
    ]);
    expect(rows.inside).toEqual([{ path: "/home/me/team/fblib/sim/x", name: "sim/x", detail: "Folder, with its own saved runs", open: false }]);
  });

  it("waits for the editors' changes to be saved: the page loads again on the folder opened", () => {
    expect(unsavedReason([])).toBeNull();
    expect(unsavedReason(["bot.yaml"])).toBe("bot.yaml has changes not saved: save it or close it first");
    expect(unsavedReason(["bot.yaml", "fields/skills.yaml", "routes/left.yaml"])).toBe(
      "bot.yaml, fields/skills.yaml and routes/left.yaml have changes not saved: save them or close them first",
    );
  });
});

describe("shortcuts", () => {
  it("say what making or removing them did", () => {
    const made: Shortcuts = {
      folder: "C:\\team",
      places: [
        { label: "Start menu", path: "C:\\Start Menu\\vexsim (team).lnk", made: true },
        { label: "desktop", path: "C:\\Desktop\\vexsim (team).lnk", made: true },
      ],
      changed: ["Start menu", "desktop"],
    };
    expect(shortcutsChanged(made, true)).toBe("Made: Start menu, C:\\Start Menu\\vexsim (team).lnk; desktop, C:\\Desktop\\vexsim (team).lnk.");
    expect(shortcutsChanged(made, false)).toBe("Removed from the Start menu and desktop.");
    expect(shortcutsChanged({ ...made, changed: [] }, false)).toBe("There were none to remove.");
    expect(shortcutsChanged({ ...LINUX, changed: undefined }, true)).toBe("None were made.");
  });

  it("list places as they're said", () => {
    expect(listing([])).toBe("");
    expect(listing(["a"])).toBe("a");
    expect(listing(["a", "b"])).toBe("a and b");
    expect(listing(["a", "b", "c"])).toBe("a, b and c");
  });
});

describe("the VS Code extension", () => {
  it("names the editors, and says where to find it once installed", () => {
    expect(editorName("codium")).toBe("VSCodium");
    expect(editorName("code-insiders")).toBe("VS Code Insiders");
    expect(editorName("other")).toBe("other");
    expect(afterInstall("cursor")).toBe("Installed. In Cursor: vexsim: Open the app, from the Command Palette (Ctrl+Shift+P), or Open in vexsim on a folder in the Explorer.");
  });
});

describe("where things are kept", () => {
  it("says what put each place there", () => {
    expect(keptNote({ what: "runs", path: "/tmp/runs", variable: "VEXSIM_RUNS_DIR", moved: true })).toBe("set by VEXSIM_RUNS_DIR");
    expect(keptNote({ what: "builds", path: "/home/me/.cache/vexsim/build", variable: "VEXSIM_CACHE_DIR", moved: false })).toBe(
      "vexsim's own place: VEXSIM_CACHE_DIR, set before vexsim starts, moves it",
    );
  });
});
