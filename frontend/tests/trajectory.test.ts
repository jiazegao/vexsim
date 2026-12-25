// vexsim's own motions' plans (src/trajectory.ts) against the Python they're ported from
// (vexsim/algorithms/control/trajectory.py), which the C++ is tested against too: the
// expected numbers are the Python's.
import { describe, expect, it } from "vitest";
import type { Limits } from "../src/trajectory";
import { merged, pathPoints, planArc, planPath } from "../src/trajectory";

const LIMITS: Limits = { maxVelocity: 64.1, maxAccel: 221.3, maxLateralAccel: 12.9, trackWidth: 10 };
const FIELDS = ["t", "s", "x", "y", "heading", "v", "omega", "a", "alpha"] as const;

interface Case {
  kind: "arc" | "path";
  x: number;
  y: number;
  heading: number;
  radius?: number;
  turn?: number;
  points?: [number, number][];
  end?: number | null;
  forwards: boolean;
  speed: number;
  count: number;
  states: number[][]; // index, then the fields
}

const PYTHON: Case[] = [
  {
    "kind": "arc", "x": 0, "y": 0, "heading": 1.5707963267948966, "radius": 18, "turn": -1.5707963267948966, "forwards": true, "speed": 64.1, "count": 194,
    states: [
      [0, 0.0, 0.0, 0.0, 0.0, 1.570796326795, 0.0, 0.0, 221.3, -12.294444444444],
      [64, 0.64, 9.224689779912, 2.312695603419, 8.826034796876, 1.058313561244, 15.23811011904, -0.84656167328, 0.0, 0.0],
      [129, 1.29, 19.129461357288, 9.24357613412, 15.726352079149, 0.508048473612, 15.23811011904, -0.84656167328, 0.0, 0.0],
      [193, 1.924761997763, 28.274333882308, 18.0, 18.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    ],
  },
  {
    "kind": "arc", "x": 48, "y": 0, "heading": 2.5, "radius": 12, "turn": 1.5707963267948966, "forwards": false, "speed": 30, "count": 159,
    states: [
      [0, 0.0, 0.0, 48.0, 0.0, 2.5, 0.0, 0.0, -221.3, 18.441666666667],
      [53, 0.53, 6.231897384242, 53.71813731401, -2.296410349475, 3.01932478202, -12.441864811997, 1.036822067666, 0.0, 0.0],
      [106, 1.06, 12.8260857346, 60.153861296717, -1.307114744098, 3.568840477883, -12.441864811997, 1.036822067666, 0.0, 0.0],
      [158, 1.573247913359, 18.849555921539, 64.795389115811, 2.432057657316, 4.070796326795, 0.0, 0.0, 0.0, 0.0],
    ],
  },
  {
    "kind": "path", "x": 0, "y": 0, "heading": 1.5707963267948966, "points": [[24, 24], [48, 0]], "end": null, "forwards": true, "speed": 64.1, "count": 360,
    states: [
      [0, 0.0, 0.0, 0.0, 0.0, 1.570796326795, 0.0, 0.0, 221.3, -18.441666666667],
      [119, 1.19, 20.751219504049, 10.26240732884, 17.352637436541, 0.700630469446, 22.847182479632, -0.564621063936, -0.352302640225, -0.008704525819],
      [240, 2.4, 39.419396978447, 27.040458391041, 23.278061060697, -0.429923748032, 11.249663638135, -1.147029355042, 13.231069978568, 1.290886031256],
      [359, 3.58356923553, 70.939939738394, 48.0, 0.0, -0.785398163397, 0.0, 0.0, 0.0, 0.0],
    ],
  },
  {
    "kind": "path", "x": 50, "y": 0, "heading": 0, "points": [[36, 12], [24, 36]], "end": null, "forwards": false, "speed": 64.1, "count": 192,
    states: [
      [0, 0.0, 0.0, 50.0, 0.0, 0.0, 0.0, 0.0, -221.3, -23.431764705882],
      [63, 0.63, 6.892318894688, 43.715241326771, 2.45458035611, -0.691615858935, -13.854764768497, -0.931477582299, -17.336792581964, 1.131390311877],
      [128, 1.28, 22.898223070313, 33.998628825858, 15.108513746082, -1.042709196462, -25.68370792697, -0.502267659906, -50.281753712018, 0.917698908178],
      [191, 1.904430680857, 46.067251798217, 24.0, 36.0, -1.107148717794, 0.0, 0.0, 0.0, 0.0],
    ],
  },
  {
    "kind": "path", "x": -48, "y": -24, "heading": 0.3, "points": [[0, -24], [24, 0], [24, 24]], "end": 3.141592653589793, "forwards": true, "speed": 40, "count": 514,
    states: [
      [0, 0.0, 0.0, -48.0, -24.0, 0.3, 0.0, 0.0, 221.3, -8.333370423447],
      [171, 1.71, 46.623373751152, -1.686120302317, -24.468129962904, 0.223381405042, 15.92961416955, 0.809907768795, -14.800727485835, 0.767867731959],
      [342, 3.42, 86.810538772602, 25.47786406965, 3.331442388109, 1.193724305804, 25.259180056712, 0.51070691175, 16.278322914794, -0.318625207731],
      [513, 5.120180364799, 110.417757974477, 24.0, 24.0, 3.14159265359, 0.0, 0.0, 0.0, 0.0],
    ],
  },
];

describe("vexsim's own motions plan as the Python does", () => {
  it.each(PYTHON.map((c, i) => [i, c] as const))("case %i", (_, c) => {
    const plan = c.kind === "arc" ? planArc(c.x, c.y, c.heading, c.radius!, c.turn!, c.forwards, c.speed, LIMITS) : planPath(c.x, c.y, c.heading, c.points!, c.forwards, c.end ?? null, c.speed, LIMITS);
    expect(plan.length).toBe(c.count);
    for (const [index, ...values] of c.states) {
      FIELDS.forEach((field, k) => expect(plan[index][field]).toBeCloseTo(values[k], 9));
    }
  });

  const DRIVE: Limits = { ...LIMITS, maxLateralAccel: 30, maxVolts: 9, kS: 0.8, kV: 0.14, kA: 0.016, kT: 0.75, startVelocity: 7, endVelocity: 9, c2: true };

  it("matches the voltage-limited C² Python plan at the joins and both boundaries", () => {
    const plan = planPath(-40, -20, 0, [[-10,-20], [10,10], [40,10]], true, null, 64.1, DRIVE);
    expect(plan.length).toBe(323);
    for (const [i, ...values] of [
      [0, 0.0, 0.0, -40.0, -20.0, 0.0, 7.0, -0.215569004344, 184.099075471934, -5.448861264075],
      [14, 0.14, 2.752703647165, -37.249730672544, -20.101958784576, -0.069039577554, 31.256334327263, -0.625329110366, 131.074345015468, 0.708491445116],
      [90, 0.9, 28.407644249688, -11.843372674805, -20.916496278909, 0.376865295146, 19.653839515449, 1.526554853012, -17.424282358949, 1.335662257904],
      [143, 1.43, 41.01293538604, -3.329335540331, -11.989876343204, 1.077126398162, 37.154606438175, 0.760311202195, 70.521139669066, -3.419481057188],
      [235, 2.35, 69.572981896727, 12.280289562031, 11.080387667907, 0.341332372221, 20.087965167027, -1.493606867347, 19.812532768881, 1.464635001803],
      [322, 3.2178290496, 97.513947854776, 40.0, 10.0, 0.0, 9.0, 0.277160148442, 0.0, 0.364624109847],
    ]) FIELDS.forEach((key, j) => expect(plan[i][key]).toBeCloseTo(values[j], 9));
    for (const { v, omega, a, alpha } of plan) {
      for (const h of [-5, 5]) {
        const drop = 0.8 + 0.75 + 0.016 * Math.abs(a + h * alpha); // over the motors' back EMF
        expect(drop).toBeLessThanOrEqual(5 + 1e-9);
        expect(drop + 0.14 * Math.abs(v + h * omega)).toBeLessThanOrEqual(9 + 1e-9);
      }
    }
  });

  it("matches the Python through points an uneven way apart", () => {
    const plan = planPath(0, 0, 0, [[24, 0], [26, 1], [60, 20]], true, null, 50, DRIVE);
    expect(plan.length).toBe(183);
    for (const [i, ...values] of [
      [0, 0.0, 0.0, 0.0, 0.0, 0.0, 7.0, -0.231754303339, 182.075821446378, -5.78972889665],
      [45, 0.45, 14.750797471621, 14.678845785716, -1.37074739592, -0.048196671699, 34.267267131551, 0.869638460121, -86.084242954932, 3.092468205104],
      [91, 0.91, 26.395999882582, 25.912430066765, 0.953388306238, 0.489132905366, 29.506655945815, 0.313983843938, 108.571104255686, -12.808122286246],
      [136, 1.36, 47.00211804894, 43.945679180648, 10.922846641429, 0.515083646942, 50.0, 0.021816255147, 0.0, -0.198813498304],
      [182, 1.819903681565, 65.444925110368, 60.0, 20.0, 0.509592264809, 9.0, -0.009253876264, 0.0, -0.006347826563],
    ]) FIELDS.forEach((key, j) => expect(plan[i][key]).toBeCloseTo(values[j], 9));
  });

  it("charges scrub only where the path bends, and keeps a volt to go with", () => {
    const drive = (kT: number) => ({ ...LIMITS, maxVelocity: 60, maxLateralAccel: 70, trackWidth: 12, maxVolts: 12, kS: 0.8, kV: 0.14, kA: 0.017, kT });
    const straight = (kT: number) => planPath(0, 0, 0, [[12, 0]], true, null, 60, drive(kT));
    const hard = straight(4.4), easy = straight(0); // six traction wheels, or none
    expect(hard[0].a).toBeCloseTo(easy[0].a, 9);
    expect(hard.at(-1)!.t).toBeLessThan(1.1 * easy.at(-1)!.t);
    expect(planArc(0, 0, 0, 18, Math.PI / 2, true, 60, drive(4.4)).at(-1)!.t).toBeLessThan(3);
  });

  it("takes points that all but coincide as one, and always ends at the last", () => {
    const near: [number, number][] = [[0.05, 0.1], [24, 12], [24.1, 12.3], [47.8, 0.2], [48, 0]];
    expect(merged(0, 0, near)).toEqual([[24, 12], [48, 0]]);
    expect(planPath(0, 0, 0, near, true, null, 60, LIMITS)).toEqual(planPath(0, 0, 0, [[24, 12], [48, 0]], true, null, 60, LIMITS));
    // the last fraction of an inch isn't worth a curve
    expect(planPath(0, 0, 0.5, [[0.1, -0.2], [0.3, 0.1]], true, null, 60, LIMITS)).toMatchObject([{ x: 0.3, y: 0.1, heading: 0.5, t: 0 }]);
    // so does the path that's followed as it's drawn, FBLib's; an FBLib from before goes through each
    const kept = pathPoints(0, 0, 0, [[24, 12], [48, 0]], null);
    expect(pathPoints(0, 0, 0, near, null)).toEqual(kept);
    expect(pathPoints(0, 0, 0, near, null, false, false).length).toBeGreaterThan(kept.length);
    // and however slow, a plan has no more states than a Brain can hold
    expect(planPath(0, 0, 0, [[48, 0]], true, null, 0.02, LIMITS).length).toBeLessThanOrEqual(6002);
  });

  it("has one state at its end, however the last bit of its time rounds", () => {
    for (const speed of [0.049, 0.05, 0.053, 0.06]) {
      // minutes long: as many states as a plan has
      const plan = planPath(0, 0, 0, [[12, 0]], true, null, speed, { maxVelocity: 64.1, maxAccel: 221.3, maxLateralAccel: 30, trackWidth: 10 });
      expect(plan.length).toBe(6001);
      expect(plan[6000].t - plan[5999].t).toBeGreaterThan(0.01);
    }
  });

  it("doesn't hang on the last bit of a number where the acceleration changes", () => {
    const line = (speed: number, maxAccel: number) => planPath(0, 0, 0, [[24, 0]], true, null, speed, { maxVelocity: 64.1, maxAccel, maxLateralAccel: 30, trackWidth: 10 });
    for (const speed of [5, 10, 20, 25, 40, 50]) {
      for (const accel of [50, 100, 200]) {
        const plan = line(speed, accel);
        const nudged = line(speed, accel * (1 - Number.EPSILON));
        expect(nudged.length).toBe(plan.length);
        nudged.forEach((state, i) => expect(Math.abs(state.a - plan[i].a)).toBeLessThan(1e-6));
      }
    }
  });

  it("ends where it's going, at a standstill", () => {
    const arc = planArc(0, 0, Math.PI / 2, 18, -Math.PI / 2, true, 64.1, LIMITS); // 90° clockwise, from facing +y
    const end = arc[arc.length - 1];
    expect([end.x, end.y, end.heading, end.v]).toEqual([expect.closeTo(18, 9), expect.closeTo(18, 9), expect.closeTo(0, 9), 0]);
    const back = planPath(0, 0, 0, [[-24, 0]], false, null, 40, LIMITS); // straight back
    expect(back[back.length - 1].x).toBeCloseTo(-24, 9);
    expect(Math.min(...back.map((s) => s.v))).toBeLessThan(-30); // backwards: negative speeds
    expect(Math.max(...back.map((s) => Math.abs(s.v)))).toBeLessThanOrEqual(40 + 1e-9);
  });
});
