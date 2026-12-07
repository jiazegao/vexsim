import { describe, expect, it } from "vitest";
import { STEP_MS, stepOf, TICK_MS } from "../src/components/Controls";
import { GROUPS } from "../src/components/KeysHelp";

describe("stepping a paused run", () => {
  it("steps 10 ms with ., and one 1 ms tick of the physics with Shift+. (>), as the pygame viewer's . does", () => {
    expect([STEP_MS, TICK_MS]).toEqual([10, 1]);
    const keys = (...pressed: { key: string; code?: string; shiftKey?: boolean }[]) => pressed.map(stepOf);
    expect(keys({ key: "." }, { key: ">", shiftKey: true }, { key: "," }, { key: " " })).toEqual([10, 1, null, null]);
    // the . key with Shift, whatever it types there (: on a German keyboard); but not : itself
    expect(keys({ key: ":", code: "Period", shiftKey: true }, { key: ":", code: "Semicolon", shiftKey: true })).toEqual([1, null]);
    expect(keys({ key: ".", code: "NumpadDecimal" })).toEqual([10]);
  });

  it("is in the list of keys", () => {
    const run = GROUPS.find((group) => group.title === "The run")!.keys;
    expect(run).toContainEqual([".", "one 10 ms step while paused"]);
    expect(run).toContainEqual(["Shift+. (>)", "one 1 ms step while paused: a tick of the physics"]);
  });
});
