import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import type { ItemKind } from "../src/protocol";
import { groupKey, keepFolded, readFolded, withFold } from "../src/sidebar";

describe("the workspace list's groups, folded away by their headings", () => {
  const kept = new Map<string, string>();
  beforeEach(() => {
    kept.clear();
    vi.stubGlobal("localStorage", {
      getItem: (key: string) => kept.get(key) ?? null,
      setItem: (key: string, value: string) => void kept.set(key, value),
    });
  });
  afterEach(() => vi.unstubAllGlobals());

  it("starts every group open, and keeps each one's choice on its own", () => {
    expect(readFolded("robot")).toBe(false); // nothing chosen yet: open
    keepFolded("log", true);
    expect(readFolded("log")).toBe(true);
    expect(readFolded("mcllog")).toBe(false); // the MCL logs' group is as it was
    keepFolded("log", false);
    expect(readFolded("log")).toBe(false);
    expect(groupKey("robotlog")).toBe("vexsim.group.robotlog");
  });

  it("reads anything else it finds kept as open", () => {
    kept.set(groupKey("program"), "closed");
    expect(readFolded("program")).toBe(false);
  });

  it("works without storage, keeping nothing", () => {
    vi.stubGlobal("localStorage", {
      getItem: () => {
        throw new Error("no storage here");
      },
      setItem: () => {
        throw new Error("no storage here");
      },
    });
    keepFolded("field", true);
    expect(readFolded("field")).toBe(false);
  });

  it("folds a group, or opens it, once", () => {
    const folded: readonly ItemKind[] = ["log", "mcllog"];
    expect(withFold([], "log", true)).toEqual(["log"]);
    expect(withFold(folded, "robot", true)).toEqual(["log", "mcllog", "robot"]);
    expect(withFold(folded, "log", false)).toEqual(["mcllog"]);
    expect(withFold(folded, "log", true)).toBe(folded); // folded already: the same list, nothing to draw again
    expect(withFold(folded, "robot", false)).toBe(folded); // open already
  });
});
