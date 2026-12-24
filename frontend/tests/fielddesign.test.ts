import { describe, expect, it } from "vitest";
import {
  changesEdits,
  colorEdits,
  colorHex,
  defaultedEdits,
  describeElement,
  describePushes,
  distanceTo,
  elementLabel,
  fieldNameEdits,
  fieldSizeEdits,
  freeSpot,
  nameEdits,
  NEW_POLYGON,
  newElement,
  numberEdits,
  obstacleNames,
  presentEdits,
  pushesEdits,
  RULES,
  SPOT_GAP,
  shapeEdits,
} from "../src/fielddesign";
import type { FieldConfig, ObstacleConfig } from "../src/protocol";

// A practice field: a barrier across the middle, a goal, a pin the robot code takes away, a
// scored stack it puts there, an obstacle with no name, and two balls.
const FIELD: FieldConfig = {
  name: "Practice",
  size_in: [144, 144],
  elements: [
    { type: "obstacle", name: "barrier", shape: "rect", pos_in: [0, 0], size_in: [48, 3] },
    { type: "obstacle", name: "red goal", shape: "circle", pos_in: [-48, 48], diameter_in: 10, color: "#d33f49" },
    { type: "obstacle", name: "pin", shape: "circle", pos_in: [24, 0], diameter_in: 4, changes: true },
    { type: "obstacle", name: "scored", shape: "circle", pos_in: [-24, 0], diameter_in: 1.5, present: false, changes: true },
    { type: "obstacle", shape: "rect", pos_in: [60, 60], size_in: [5, 5], heading_deg: 30 },
    { type: "piece", name: "ball 1", pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25, color: "#eda100" },
    { type: "piece", name: "ball 2", pos_in: [24, -24], diameter_in: 7, mass_kg: 0.25, color: "#eda100" },
  ],
};
const EMPTY: FieldConfig = { name: "Empty", size_in: [144, 144] };
const set = (location: string, value: unknown) => ({ location, op: "set", value });
const remove = (location: string) => ({ location, op: "remove" });
const rename = (location: string, value: string) => ({ location, op: "rename", value });

describe("numbers in a field's forms", () => {
  it("leaves a key out for its default, blank or typed, and sets any other number", () => {
    const at = "elements[1].reflectivity";
    expect(numberEdits(at, "its reflectivity", RULES.reflectivity, 0.42, null)).toEqual([remove(at)]);
    expect(numberEdits(at, "its reflectivity", RULES.reflectivity, 0.42, 1)).toEqual([remove(at)]);
    expect(numberEdits(at, "its reflectivity", RULES.reflectivity, 1, null)).toEqual([]); // at its default already
    expect(numberEdits(at, "its reflectivity", RULES.reflectivity, 1, 1)).toEqual([]);
    expect(numberEdits(at, "its reflectivity", RULES.reflectivity, 1, 0.5)).toEqual([set(at, 0.5)]);
    expect(numberEdits(at, "its reflectivity", RULES.reflectivity, 0.5, 0.5)).toEqual([]);
  });

  it("takes a number with none for its default away when blank (height: taller than the sensors)", () => {
    const at = "elements[1].height_in";
    expect(numberEdits(at, "its height", RULES.height, null, null)).toEqual([]);
    expect(numberEdits(at, "its height", RULES.height, 6, null)).toEqual([remove(at)]);
    expect(numberEdits(at, "its height", RULES.height, null, 6)).toEqual([set(at, 6)]);
  });

  it("leaves a part on the floor by leaving its bottom out", () => {
    const at = "elements[0].bottom_in";
    expect(numberEdits(at, "its bottom", RULES.bottom, 0, null)).toEqual([]); // on the floor already
    expect(numberEdits(at, "its bottom", RULES.bottom, 3.4, null)).toEqual([remove(at)]);
    expect(numberEdits(at, "its bottom", RULES.bottom, 3.4, 0)).toEqual([remove(at)]);
    expect(numberEdits(at, "its bottom", RULES.bottom, 0, 3.4)).toEqual([set(at, 3.4)]);
    expect(() => numberEdits(at, "Its bottom", RULES.bottom, 0, -1)).toThrow("Its bottom is 0 or more.");
  });

  it("refuses what field.py refuses, saying why", () => {
    expect(() => numberEdits("elements[5].mass_kg", "ball 1's mass", RULES.mass, 0.25, null)).toThrow("ball 1's mass needs a number.");
    expect(() => numberEdits("elements[5].mass_kg", "ball 1's mass", RULES.mass, 0.25, 0)).toThrow("ball 1's mass is more than 0.");
    expect(() => numberEdits("elements[5].restitution", "ball 1's restitution", RULES.restitution, 0.3, 1.5)).toThrow("ball 1's restitution is 1 or less.");
    expect(() => numberEdits("elements[5].friction", "ball 1's friction", RULES.friction, 0.4, -0.1)).toThrow("ball 1's friction is 0 or more.");
    expect(() => numberEdits("pushes.count", "The pushes' count", RULES.count, 4, 2.5)).toThrow("The pushes' count is a whole number.");
    expect(() => numberEdits("pushes.count", "The pushes' count", RULES.count, 4, 0)).toThrow("The pushes' count is 1 or more.");
    expect(() => numberEdits("pushes.count", "The pushes' count", RULES.count, 4, 101)).toThrow("The pushes' count is 100 or less.");
    expect(numberEdits("pushes.count", "The pushes' count", RULES.count, 4, 100)).toEqual([set("pushes.count", 100)]);
    expect(numberEdits("pushes.after_s", "The pushes' start", RULES.after, 3, 0)).toEqual([set("pushes.after_s", 0)]); // none sooner than the start
    expect(numberEdits("elements[0].pos_in[1]", "barrier's y", RULES.position, 0, -60)).toEqual([set("elements[0].pos_in[1]", -60)]);
  });

  it("writes a box ticked or unticked by leaving its key out at the default", () => {
    expect(defaultedEdits("elements[0].solid", false, true, true)).toEqual([set("elements[0].solid", false)]);
    expect(defaultedEdits("elements[0].solid", true, false, true)).toEqual([remove("elements[0].solid")]);
    expect(defaultedEdits("elements[0].solid", true, true, true)).toEqual([]);
  });
});

describe("the field itself", () => {
  it("names it, a blank name being the default's", () => {
    expect(fieldNameEdits(FIELD, "Home field")).toEqual([set("name", "Home field")]);
    expect(fieldNameEdits(FIELD, "  ")).toEqual([remove("name")]);
    expect(fieldNameEdits({ ...FIELD, name: "V5RC field (empty)" }, "")).toEqual([]);
  });

  it("sizes its walls a number at a time where size_in is written, or writes all of it", () => {
    expect(fieldSizeEdits(FIELD, true, 0, 140.4)).toEqual([set("size_in[0]", 140.4)]);
    expect(fieldSizeEdits(FIELD, true, 1, 144)).toEqual([]);
    expect(fieldSizeEdits({ name: "Bare" }, false, 1, 140.4)).toEqual([set("size_in", [144, 140.4])]); // the default's other number
    expect(() => fieldSizeEdits(FIELD, true, 1, 0)).toThrow("The field's width (y) is more than 0.");
  });
});

describe("elements", () => {
  it("are named and described as the list shows them", () => {
    const elements = FIELD.elements!;
    // an unnamed one as the physics names it: its kind and place among its kind's, from 0
    expect(elements.map((_, i) => elementLabel(FIELD, i))).toEqual(["barrier", "red goal", "pin", "scored", "obstacle 4", "ball 1", "ball 2"]);
    expect(elements.map(describeElement)).toEqual([
      "rectangle 48 × 3 in at 0, 0",
      "circle ⌀ 10 in at -48, 48",
      "circle ⌀ 4 in at 24, 0",
      "circle ⌀ 1.5 in at -24, 0, away at the start",
      "rectangle 5 × 5 in at 60, 60, turned 30°",
      "piece ⌀ 7 in, 0.25 kg at -24, 24",
      "piece ⌀ 7 in, 0.25 kg at 24, -24",
    ]);
  });

  it("describes a polygon by its corners and how far across it is, and a raised one by its bottom", () => {
    const tube: ObstacleConfig = { type: "obstacle", shape: "polygon", pos_in: [68.33, 58.76], points_in: [[1.87, -2.12], [1.87, 2.12], [-1.23, 1.35], [-1.23, -1.35]], heading_deg: 180, bottom_in: 3.4 };
    expect(describeElement(tube)).toBe("polygon of 4 corners, 5.65 in across at 68.33, 58.76, turned 180°, 3.4 in up");
    expect(describeElement({ ...tube, shape: "circle", diameter_in: 3, bottom_in: 0, present: false })).toBe("circle ⌀ 3 in at 68.33, 58.76, away at the start");
  });

  it("knows how far a point is from a polygon's edge, turned, as field.py does", () => {
    const square: ObstacleConfig = { type: "obstacle", shape: "polygon", pos_in: [10, 0], points_in: [[1, -1], [1, 1], [-1, 1], [-1, -1]], heading_deg: 45 };
    expect(distanceTo(square, [10, 0])).toBeCloseTo(-1); // inside, 1 from each edge
    expect(distanceTo(square, [10 + Math.SQRT2 + 2, 0])).toBeCloseTo(2); // off its corner, turned onto +x
    expect(distanceTo({ ...square, points_in: [...square.points_in!].reverse() }, [10, 3])).toBeCloseTo(3 - Math.SQRT2); // either way round
  });

  it("knows how far a point is from an element's edge, as field.py does", () => {
    const [barrier, goal] = FIELD.elements!;
    expect(distanceTo(barrier, [0, 6])).toBeCloseTo(4.5);
    expect(distanceTo(barrier, [30, 0])).toBeCloseTo(6);
    expect(distanceTo(barrier, [0, 0])).toBeCloseTo(-1.5); // inside
    expect(distanceTo(barrier, [27, 5.5])).toBeCloseTo(5); // off its corner
    expect(distanceTo(goal, [-48, 58])).toBeCloseTo(5);
    const turned: ObstacleConfig = { type: "obstacle", shape: "rect", pos_in: [0, 0], size_in: [10, 2], heading_deg: 90 };
    expect(distanceTo(turned, [0, 6])).toBeCloseTo(1); // its length runs along y
  });

  it("names the obstacles as vexsim::set_element finds them: one with no name by its place among them", () => {
    expect([...obstacleNames(FIELD.elements!)]).toEqual([
      [0, "barrier"],
      [1, "red goal"],
      [2, "pin"],
      [3, "scored"],
      [4, "obstacle 4"],
    ]);
  });
});

describe("a new element", () => {
  /** Whether it's inside the walls and clear of every element by the gap. */
  const roomFor = (field: FieldConfig, at: [number, number], radius: number) => {
    const [w, h] = field.size_in!;
    const inside = Math.abs(at[0]) + radius + SPOT_GAP <= w / 2 && Math.abs(at[1]) + radius + SPOT_GAP <= h / 2;
    return inside && (field.elements ?? []).every((e) => distanceTo(e, at) - radius >= SPOT_GAP - 1e-9);
  };

  it("goes in the middle of an empty field", () => {
    expect(newElement(EMPTY, "rect")).toEqual({ type: "obstacle", name: "obstacle 1", shape: "rect", pos_in: [0, 0], size_in: [6, 6] });
    expect(newElement(EMPTY, "polygon")).toEqual({ type: "obstacle", name: "obstacle 1", shape: "polygon", pos_in: [0, 0], points_in: NEW_POLYGON });
    expect(newElement(EMPTY, "circle")).toEqual({ type: "obstacle", name: "obstacle 1", shape: "circle", pos_in: [0, 0], diameter_in: 4 });
    expect(newElement(EMPTY, "piece")).toEqual({ type: "piece", name: "piece 1", pos_in: [0, 0], diameter_in: 4, mass_kg: 0.1 });
  });

  it("goes where there's room nearest the middle, on the grid, inside the walls", () => {
    const barrier: FieldConfig = { size_in: [144, 144], elements: [FIELD.elements![0]] };
    expect(newElement(barrier, "rect").pos_in).toEqual([0, 12]); // a 6 in square clear of the 3 in wide barrier
    expect(newElement(barrier, "circle").pos_in).toEqual([0, 6]);
    for (const kind of ["rect", "circle", "piece"] as const) {
      const made = newElement(FIELD, kind);
      const radius = kind === "rect" ? Math.hypot(6, 6) / 2 : kind === "circle" ? 2 : 3.5;
      expect(roomFor(FIELD, made.pos_in as [number, number], radius), kind).toBe(true);
    }
  });

  it("is named so no element or obstacle has its name; a piece is like the field's last", () => {
    expect(newElement(FIELD, "rect").name).toBe("obstacle 1");
    const taken: FieldConfig = { ...FIELD, elements: [...FIELD.elements!, { type: "obstacle", name: "obstacle 1", shape: "circle", pos_in: [-60, -60], diameter_in: 2 }] };
    expect(newElement(taken, "circle").name).toBe("obstacle 2");
    expect(newElement(FIELD, "piece")).toMatchObject({ type: "piece", name: "ball 3", diameter_in: 7, mass_kg: 0.25, color: "#eda100" });
  });

  it("on a field too small for it goes where it has the most room", () => {
    const crowded: FieldConfig = { size_in: [20, 20], elements: [{ type: "piece", name: "ball", pos_in: [0, 0], diameter_in: 14, mass_kg: 0.2 }] };
    const at = freeSpot(crowded, 2);
    expect(at).toEqual([6, 6]); // a corner of the grid, as far from the ball as it gets
    expect(freeSpot({ size_in: [4, 4] }, 3)).toEqual([0, 0]); // no room at all: the middle
  });
});

describe("an obstacle's shape", () => {
  it("writes the size the new shape needs where the old one's was", () => {
    expect(shapeEdits(FIELD, 1, "rect")).toEqual([set("elements[1].shape", "rect"), rename("elements[1].diameter_in", "size_in"), set("elements[1].size_in", [10, 10])]);
    expect(shapeEdits(FIELD, 0, "circle")).toEqual([set("elements[0].shape", "circle"), rename("elements[0].size_in", "diameter_in"), set("elements[0].diameter_in", 3)]);
  });

  it("takes a rectangle's turn away from the circle it becomes", () => {
    expect(shapeEdits(FIELD, 4, "circle")).toEqual([
      set("elements[4].shape", "circle"),
      rename("elements[4].size_in", "diameter_in"),
      set("elements[4].diameter_in", 5),
      remove("elements[4].heading_deg"),
    ]);
  });

  it("makes a polygon of a rectangle's corners or an octagon in a circle, and back", () => {
    expect(shapeEdits(FIELD, 0, "polygon")).toEqual([
      set("elements[0].shape", "polygon"),
      rename("elements[0].size_in", "points_in"),
      set("elements[0].points_in", [
        [24, 1.5],
        [-24, 1.5],
        [-24, -1.5],
        [24, -1.5],
      ]),
    ]); // (its turn kept: a polygon turns)
    const [octagon] = shapeEdits(FIELD, 1, "polygon").filter((e) => e.op === "set" && e.location.endsWith("points_in"));
    expect(octagon.value).toEqual([
      [5, 0],
      [3.536, 3.536],
      [0, 5],
      [-3.536, 3.536],
      [-5, 0],
      [-3.536, -3.536],
      [0, -5],
      [3.536, -3.536],
    ]);
    const hexagon: FieldConfig = { elements: [{ type: "obstacle", shape: "polygon", pos_in: [0, 0], points_in: NEW_POLYGON, heading_deg: 10 }] };
    expect(shapeEdits(hexagon, 0, "rect")).toEqual([set("elements[0].shape", "rect"), rename("elements[0].points_in", "size_in"), set("elements[0].size_in", [6, 5.196])]);
    expect(shapeEdits(hexagon, 0, "circle")).toEqual([
      set("elements[0].shape", "circle"),
      rename("elements[0].points_in", "diameter_in"),
      set("elements[0].diameter_in", 6),
      remove("elements[0].heading_deg"),
    ]);
  });

  it("keeps a size of the new shape's already written, and takes the old one away", () => {
    const both: FieldConfig = { elements: [{ type: "obstacle", shape: "rect", pos_in: [0, 0], size_in: [4, 8], diameter_in: 3 }] };
    expect(shapeEdits(both, 0, "circle")).toEqual([set("elements[0].shape", "circle"), remove("elements[0].size_in")]);
    expect(shapeEdits(FIELD, 1, "circle")).toEqual([]); // as it is
    expect(shapeEdits(FIELD, 5, "rect")).toEqual([]); // a piece has none
  });
});

describe("the rules an obstacle keeps", () => {
  it("names an element, a blank name taking its name away", () => {
    expect(nameEdits(FIELD, 1, "home goal")).toEqual([set("elements[1].name", "home goal")]);
    expect(nameEdits(FIELD, 1, "")).toEqual([remove("elements[1].name")]);
    expect(nameEdits(FIELD, 4, "")).toEqual([]); // it has none
    expect(nameEdits(FIELD, 5, "ball 2")).toEqual([set("elements[5].name", "ball 2")]); // pieces may share one
    expect(nameEdits(FIELD, 1, "barrier")).toEqual([set("elements[1].name", "barrier")]); // so may obstacles the code doesn't change
  });

  it("keeps the name of obstacles the robot code changes theirs alone, and their start alike", () => {
    expect(() => nameEdits(FIELD, 2, "")).toThrow("The robot code changes pin, which it finds by its name: it needs one.");
    expect(() => nameEdits(FIELD, 2, "barrier")).toThrow('Another obstacle is called "barrier" too, which the robot code doesn\'t change: pin is one it changes, and the obstacles of a name it changes all change.');
    expect(() => nameEdits(FIELD, 0, "pin")).toThrow('"pin" is the name of an obstacle the robot code changes (elements[2]): an obstacle that stays can\'t have it.');
    expect(() => nameEdits(FIELD, 2, "obstacle 4")).toThrow('Another obstacle is called "obstacle 4" too'); // the unnamed one, to the physics
    expect(() => nameEdits(FIELD, 2, "scored")).toThrow('"scored" is the name of obstacles the robot code changes that are away at the start: pin isn\'t, and they come and go together.');
    expect(nameEdits(FIELD, 2, "pin 1")).toEqual([set("elements[2].name", "pin 1")]);
    // a part of the pin, raised: it joins the pin, which the code takes away with it
    const part: ObstacleConfig = { type: "obstacle", name: "pin top", shape: "circle", pos_in: [24, 0], diameter_in: 2, bottom_in: 4, changes: true };
    expect(nameEdits({ elements: [...FIELD.elements!, part] }, 7, "pin")).toEqual([set("elements[7].name", "pin")]);
  });

  it("isn't away at the start unless the robot code puts it there (changes), and all of its name with it", () => {
    expect(() => presentEdits(FIELD, 1, false)).toThrow("red goal can be away at the start only if the robot code puts it there: tick Changes first.");
    expect(presentEdits(FIELD, 2, false)).toEqual([set("elements[2].present", false)]);
    expect(presentEdits(FIELD, 3, true)).toEqual([remove("elements[3].present")]);
    const parts: FieldConfig = { elements: [FIELD.elements![3], { ...FIELD.elements![3], pos_in: [-24, 3], bottom_in: 2 } as ObstacleConfig] };
    expect(presentEdits(parts, 1, true)).toEqual([remove("elements[0].present"), remove("elements[1].present")]);
  });

  it("changes only with a name, every obstacle of it together, and keeps changing while it's away at the start", () => {
    expect(() => changesEdits(FIELD, 3, false)).toThrow('scored isn\'t there at the start, so the robot code must put it there: tick "At start" before unticking Changes.');
    expect(changesEdits(FIELD, 2, false)).toEqual([remove("elements[2].changes")]);
    expect(changesEdits(FIELD, 1, true)).toEqual([set("elements[1].changes", true)]);
    expect(() => changesEdits(FIELD, 4, true)).toThrow("Give obstacle 4 a name first: the robot code changes it by its name (vexsim::set_element).");
    // a cup and the pin in it, one name: ticked on one, ticked on both
    const twins: FieldConfig = { elements: [FIELD.elements![1], { ...FIELD.elements![1], diameter_in: 3, bottom_in: 6 } as ObstacleConfig] };
    expect(changesEdits(twins, 1, true)).toEqual([set("elements[0].changes", true), set("elements[1].changes", true)]);
    const unlike: FieldConfig = { elements: [FIELD.elements![1], { ...FIELD.elements![1], present: false } as ObstacleConfig] };
    expect(() => changesEdits(unlike, 0, true)).toThrow('Another obstacle called "red goal" (elements[1]) is away at the start: the obstacles of a name the robot code changes come and go together, so they start alike.');
    const away: FieldConfig = { elements: [FIELD.elements![3], { ...FIELD.elements![3], present: true } as ObstacleConfig] };
    expect(() => changesEdits(away, 1, false)).toThrow('scored, of the same name, isn\'t there at the start, so the robot code must put it there');
  });
});

describe("colors", () => {
  it("shows a color as the color box takes it, #rrggbb", () => {
    expect(colorHex("#D33F49")).toBe("#d33f49");
    expect(colorHex("#abc")).toBe("#aabbcc");
    expect(colorHex("red")).toBeNull();
    expect(colorHex(null)).toBeNull();
  });

  it("writes one picked, and takes it away", () => {
    expect(colorEdits("elements[1].color", "#d33f49", "#00FF00")).toEqual([set("elements[1].color", "#00ff00")]);
    expect(colorEdits("elements[1].color", "#d33f49", "#d33f49")).toEqual([]);
    expect(colorEdits("elements[1].color", "#d33f49", null)).toEqual([remove("elements[1].color")]);
    expect(colorEdits("elements[0].color", null, null)).toEqual([]);
    expect(() => colorEdits("elements[0].color", null, "green")).toThrow('A color is written "#rrggbb": "green" isn\'t one.');
  });
});

describe("pushes", () => {
  it("are added, one shove at the defaults, and taken away", () => {
    expect(pushesEdits(FIELD, true)).toEqual([set("pushes", { count: 1 })]);
    expect(pushesEdits(FIELD, false)).toEqual([]);
    const pushed: FieldConfig = { ...FIELD, pushes: { count: 4, distance_in: 4 } };
    expect(pushesEdits(pushed, true)).toEqual([]);
    expect(pushesEdits(pushed, false)).toEqual([remove("pushes")]);
  });

  it("are said in a few words, the defaults filling in what isn't written", () => {
    expect(describePushes({ count: 4, distance_in: 4, after_s: 3, within_s: 12 })).toBe("4 shoves of 4 in, at random from 3 s to 15 s into the run");
    expect(describePushes({ count: 1 })).toBe("1 shove of 4 in, at random from 3 s to 15 s into the run");
    expect(describePushes({ count: 3, distance_in: 6.5, after_s: 0, within_s: 10 })).toBe("3 shoves of 6.5 in, at random from 0 s to 10 s into the run");
  });
});

it("adds an autonomous divider without reserving space for a physical object", () => {
  const line = { type: "autonomous_line", pos_in: [0, 0] } as const;
  expect(newElement({ elements: [] }, "autonomous_line")).toEqual(line);
  expect(distanceTo({ ...line, pos_in: [0, 0] }, [0, 0])).toBe(Infinity);
});
