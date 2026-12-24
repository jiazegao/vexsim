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
    "kind": "path", "x": 0, "y": 0, "heading": 1.5707963267948966, "points": [[24, 24], [48, 0]], "end": null, "forwards": true, "speed": 64.1, "count": 359,
    states: [
      [0, 0.0, 0.0, 0.0, 0.0, 1.570796326795, 0.0, 0.0, 221.3, -18.441666666667],
      [119, 1.19, 20.767952930043, 10.275188143099, 17.363438285229, 0.700217565111, 22.863060757443, -0.56422893357, -0.33145981802, -0.008177594201],
      [239, 2.39, 39.315670692971, 26.945920515784, 23.32073067213, -0.4192776297, 11.159700388489, -1.156340768234, 12.85501249917, 1.373709374722],
      [358, 3.57991426049, 70.939939738394, 48.0, 0.0, -0.785398163397, 0.0, 0.0, 0.0, 0.0],
    ],
  },
  {
    "kind": "path", "x": 50, "y": 0, "heading": 0, "points": [[36, 12], [24, 36]], "end": null, "forwards": false, "speed": 64.1, "count": 194,
    states: [
      [0, 0.0, 0.0, 50.0, 0.0, 0.0, 0.0, 0.0, -221.3, -23.431764705882],
      [64, 0.64, 7.013589585241, 43.622053642218, 2.532185999169, -0.699685830888, -14.026600359204, -0.919931922589, -17.562653169307, 1.21964408114],
      [129, 1.29, 22.503420849669, 34.198984591915, 14.768329175195, -1.03477454033, -24.988003888032, -0.51636748922, -47.523149162792, 0.951503078778],
      [193, 1.929538682088, 46.067251798217, 24.0, 36.0, -1.107148717794, 0.0, 0.0, 0.0, 0.0],
    ],
  },
  {
    "kind": "path", "x": -48, "y": -24, "heading": 0.3, "points": [[0, -24], [24, 0], [24, 24]], "end": 3.141592653589793, "forwards": true, "speed": 40, "count": 514,
    states: [
      [0, 0.0, 0.0, -48.0, -24.0, 0.3, 0.0, 0.0, 221.3, -8.333370423447],
      [171, 1.71, 46.636845370793, -1.672989960523, -24.465116881405, 0.224068816833, 15.928828224517, 0.809959767859, -14.896791702002, 0.768165869945],
      [342, 3.42, 86.755714249341, 25.457529503357, 3.280528480217, 1.19261201174, 25.278914731153, 0.510329929988, 18.171810631183, -0.376132860009],
      [513, 5.122593327911, 110.417757974477, 24.0, 24.0, 3.14159265359, 0.0, 0.0, 0.0, 0.0],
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
      [0, 0.0, 0.0, -40.0, -20.0, 0.0, 7.0, -0.215569004344, 184.07901073542, -5.446620980524],
      [14, 0.14, 2.752471199912, -37.249962589295, -20.101943089153, -0.069034883584, 31.259641919125, -0.623523972083, 131.197255086765, 0.703638092086],
      [90, 0.9, 28.416116885083, -11.835485734748, -20.91340084242, 0.377522505512, 19.627193533783, 1.528622837349, -17.666911773097, 1.353424311525],
      [143, 1.43, 41.01273389819, -3.329430608631, -11.99005399278, 1.077122370118, 37.196203608862, 0.758621742925, 70.332273404841, -3.420554628235],
      [235, 2.35, 69.568346610488, 12.275919945079, 11.078840953256, 0.341676972763, 20.070503338166, -1.49490901876, 20.068138375723, 1.483247075878],
      [322, 3.217610440204, 97.513947854776, 40.0, 10.0, 0.0, 9.0, 0.277160148442, 0.0, 0.367306000858],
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
    expect(plan.length).toBe(184);
    for (const [i, ...values] of [
      [0, 0.0, 0.0, 0.0, 0.0, 0.0, 7.0, -0.231754303339, 182.066486942709, -5.788650991538],
      [45, 0.45, 14.753540146085, 14.681585334559, -1.370878297984, -0.048126962107, 34.284882007012, 0.868998790107, -85.929692190093, 3.102221396126],
      [91, 0.91, 26.266772438664, 25.798355980944, 0.892668991307, 0.488419335668, 28.111710255071, 0.236804257273, 82.706658777488, -21.45149416332],
      [137, 1.37, 47.286130371147, 44.192832118167, 11.062769564963, 0.515204091029, 50.0, 0.020687659853, 0.0, -0.198876604259],
      [183, 1.824223461875, 65.444925110368, 60.0, 20.0, 0.509592264809, 9.0, -0.009253876264, 0.0, -0.006346708979],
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
    // the path that's followed as it's drawn (FBLib's) goes through every point
    expect(pathPoints(0, 0, 0, near, null).length).toBeGreaterThan(pathPoints(0, 0, 0, [[24, 12], [48, 0]], null).length);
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
