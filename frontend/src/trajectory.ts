// How vexsim's own motions plan (vexsim/bridge/cpp/motions/include/vexsim/trajectory.hpp, and
// vexsim/algorithms/control/trajectory.py), step for step: an arc, or a smooth path through
// points, timed on a speed profile within the limits of each side's wheel speed, of speeding
// up and slowing down, and of turning at speed. The autonomous maker draws these plans.
//
// Inches, seconds, and headings in radians counter-clockwise from +x. (Square roots, not
// Math.hypot, so the three agree.)

/** A moment of a plan: when (s), how far along (in), where (in, and the robot's heading),
 * forward speed (in/s, negative backwards) and turning (rad/s), and their rates of change. */
export interface State {
  t: number;
  s: number;
  x: number;
  y: number;
  heading: number;
  v: number;
  omega: number;
  a: number;
  alpha: number;
}

/** The fastest either side's wheels may go (in/s), how fast the robot may speed up and slow
 * down (in/s^2), how hard it may turn at speed (in/s^2), and how far apart its wheels are (in). */
export interface Limits {
  maxVelocity: number;
  maxAccel: number;
  maxLateralAccel: number;
  trackWidth: number;
  maxVolts?: number;
  maxDrop?: number; // volts over the motors' back EMF (they drive the current)
  kS?: number;
  kV?: number;
  kA?: number;
  kT?: number;
  startVelocity?: number;
  endVelocity?: number;
  c2?: boolean;
}

const PI = 3.14159265358979323846;
const STEP = 0.25; // inches between the samples a path is timed at
export const MERGE = 0.5; // inches: a point nearer than this to the one before is the same point
export const MERGE_START = 1.5; // ...and one nearer than this to where the robot stands: it's there
const EASE = 1; // inches either way that a path's bend is averaged over
const MOST_STATES = 6000; // a minute's: a longer plan has them further apart
const SAME_TIME = 1e-9; // s: a state this near the end is the end, however the last bit rounds
const TURNING = 0.15; // rad/s: turning faster than this, the scrub is all there

interface Sample {
  s: number;
  x: number;
  y: number;
  heading: number; // which way the path goes
  curvature: number; // radians per inch, counter-clockwise positive
}

function wrap(angle: number): number {
  // into (-pi, pi], as C's fmod does it
  angle = (angle + PI) % (2 * PI);
  if (angle <= 0) angle += 2 * PI;
  return angle - PI;
}

function distance(x0: number, y0: number, x1: number, y1: number): number {
  return Math.sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
}

function still(): State {
  return { t: 0, s: 0, x: 0, y: 0, heading: 0, v: 0, omega: 0, a: 0, alpha: 0 };
}

/** The path's samples, with how it bends averaged over EASE either way. Where two of its pieces
 * join, the bend jumps from one sample to the next. No robot's turning can, and a plan that
 * keeps its wheels within their volts would all but stop there. */
function eased(path: readonly Sample[]): readonly Sample[] {
  const n = path.length;
  if (n < 3) return path;
  const turned = new Array<number>(n).fill(0); // up to each sample (radians)
  for (let j = 1; j < n; j++) turned[j] = turned[j - 1] + ((path[j].curvature + path[j - 1].curvature) / 2) * (path[j].s - path[j - 1].s);
  const past = [1, 1]; // the samples just past either end of the stretch
  const upTo = (s: number, end: 0 | 1) => {
    while (past[end] < n - 1 && path[past[end]].s <= s) past[end]++;
    const p = path[past[end] - 1];
    const q = path[past[end]];
    const ds = q.s - p.s;
    const f = ds > 1e-12 ? (s - p.s) / ds : 0;
    return turned[past[end] - 1] + ((p.curvature + (p.curvature + f * (q.curvature - p.curvature))) / 2) * (s - p.s);
  };
  return path.map((sample, j) => {
    const reach = Math.min(EASE, Math.min(sample.s - path[0].s, path[n - 1].s - sample.s));
    if (j === 0 || j === n - 1 || !(reach > 1e-9)) return sample;
    const from = upTo(sample.s - reach, 0);
    const to = upTo(sample.s + reach, 1);
    return { ...sample, curvature: (to - from) / (2 * reach) };
  });
}

/** The path's samples timed: as fast as the limits let it go at each sample, with the states every `dt` seconds (and at the end). */
function profile(path: readonly Sample[], forwards: boolean, speed: number, limits: Limits, dt: number): State[] {
  const n = path.length;
  const side = forwards ? 1 : -1;
  if (n < 2) {
    const state = still();
    if (n === 1) {
      state.x = path[0].x;
      state.y = path[0].y;
      state.heading = path[0].heading - (forwards ? 0 : PI);
    }
    return [state];
  }
  const v = new Array<number>(n);
  const t = new Array<number>(n).fill(0);
  const accel = new Array<number>(n).fill(0);
  for (let j = 0; j < n; j++) {
    const bend = Math.abs(path[j].curvature);
    let cap = Math.min(speed, limits.maxVelocity / (1 + (bend * limits.trackWidth) / 2));
    if (bend > 1e-9) cap = Math.min(cap, Math.sqrt(limits.maxLateralAccel / bend));
    v[j] = cap;
  }
  const kS = limits.kS ?? 0, kT = limits.kT ?? 0;
  const budget = (limits.maxVolts ?? 10.5) - kS - kT;
  if (!(budget > 0)) throw new RangeError("maxVolts must exceed kS + kT");
  const half = limits.trackWidth / 2;
  const ka = limits.kA ?? 0;
  // Solve for the larger endpoint speed with both wheels inside both budgets: their volts, and
  // those of them over the back EMF. Friction takes its share of the second too, scrub only in a
  // bend. A drive that scrubs hard always keeps a volt to go with.
  function reach(j: number, u?: number): number {
    const p = path[j - 1], q = path[j];
    const ds = q.s - p.s;
    if (ds <= 1e-12) return u ?? Infinity;
    const bend = Math.max(Math.abs(p.curvature), Math.abs(q.curvature)), g = 1 + half * bend;
    let a = (ka * half * Math.abs(q.curvature - p.curvature)) / ds;
    const b = (limits.kV ?? 0) * g;
    const scrub = kT * Math.tanh((bend * Math.max(v[j - 1], v[j])) / TURNING);
    let c = budget, d = Math.max(1, (limits.maxDrop ?? 5) - kS - scrub), cap = Infinity;
    if (u !== undefined) {
      const r = (ka * g) / (2 * ds);
      a += r;
      c += r * u * u;
      d += r * u * u;
      cap = Math.sqrt(u * u + 2 * limits.maxAccel * ds);
    }
    if (a > 0 || b > 0) cap = Math.min(cap, (2 * c) / (b + Math.sqrt(b * b + 4 * a * c)));
    if (a > 0) cap = Math.min(cap, Math.sqrt(d / a));
    return cap;
  }
  v[0] = Math.min(v[0], Math.max(0, limits.startVelocity ?? 0));
  v[n - 1] = Math.min(v[n - 1], Math.max(0, limits.endVelocity ?? 0));
  for (let j = 1; j < n; j++) {
    const cap = reach(j);
    v[j - 1] = Math.min(v[j - 1], cap);
    v[j] = Math.min(v[j], cap);
  }
  for (let j = 1; j < n; ++j) v[j] = Math.min(v[j], reach(j, v[j - 1]));
  for (let j = n - 1; j > 0; --j) v[j - 1] = Math.min(v[j - 1], reach(j, v[j]));
  for (let j = 1; j < n; j++) {
    const ds = path[j].s - path[j - 1].s;
    const sum = v[j] + v[j - 1];
    t[j] = t[j - 1] + (sum > 1e-12 ? (2 * ds) / sum : 0);
    accel[j] = ds > 1e-12 ? (v[j] * v[j] - v[j - 1] * v[j - 1]) / (2 * ds) : 0;
  }
  const states: State[] = [];
  const end = t[n - 1];
  dt = Math.max(dt, end / MOST_STATES);
  let j = 1; // the samples j - 1 and j bracket the time
  for (let k = 0; ; k++) {
    const time = k * dt > end - SAME_TIME ? end : k * dt;
    while (j < n - 1 && t[j] < time + SAME_TIME) j++; // (at a sample, what comes after it)
    const tau = time - t[j - 1];
    let s = path[j - 1].s + v[j - 1] * tau + 0.5 * accel[j] * tau * tau;
    s = Math.max(path[j - 1].s, Math.min(path[j].s, s));
    const speedNow = time >= end ? v[n - 1] : Math.max(0, v[j - 1] + accel[j] * tau);
    const ds = path[j].s - path[j - 1].s;
    const f = ds > 1e-12 ? (s - path[j - 1].s) / ds : 0;
    const p = path[j - 1];
    const q = path[j];
    const curvature = p.curvature + f * (q.curvature - p.curvature);
    const stopped = time >= end;
    const slope = ds > 1e-12 ? (q.curvature - p.curvature) / ds : 0;
    const a = stopped ? 0 : accel[j];
    states.push({
      t: time,
      s,
      x: p.x + f * (q.x - p.x),
      y: p.y + f * (q.y - p.y),
      heading: p.heading + f * (q.heading - p.heading) - (forwards ? 0 : PI),
      v: side * speedNow,
      omega: curvature * speedNow,
      a: side * a,
      alpha: curvature * a + slope * speedNow * speedNow,
    });
    if (stopped) return states;
  }
}

/** An arc from (x, y), facing `heading`: `radius` inches, turning the robot `turn` radians
 * (counter-clockwise positive), forwards or backwards, at most `speed` in/s. */
export function planArc(x: number, y: number, heading: number, radius: number, turn: number, forwards: boolean, speed: number, limits: Limits, dt = 0.01): State[] {
  const length = Math.abs(radius * turn);
  const count = Math.max(2, Math.ceil(length / STEP));
  const travel = heading + (forwards ? 0 : PI); // the way it goes
  const bend = length > 1e-12 ? turn / length : 0;
  const path: Sample[] = [];
  for (let i = 0; i <= count; i++) {
    const s = (length * i) / count;
    const h = travel + bend * s;
    let px = x + s * Math.cos(travel);
    let py = y + s * Math.sin(travel);
    if (Math.abs(bend) > 1e-12) {
      px = x + (Math.sin(h) - Math.sin(travel)) / bend;
      py = y - (Math.cos(h) - Math.cos(travel)) / bend;
    }
    path.push({ s, x: px, y: py, heading: h, curvature: bend });
  }
  return profile(path, forwards, speed, limits, dt);
}

/** A smooth path from (x, y), facing `heading`, through `points`: it sets off the way the
 * robot faces (backwards: the way it faces away from), bends through each point as a
 * Catmull-Rom curve does, and ends facing `endHeading` (the robot's, radians) or, if null,
 * the way the last stretch goes. At most `speed` in/s.
 *
 * Points that all but coincide are one point (`merged`): a curve between two of them would be a
 * tight little loop, driven at a crawl. The path always ends at its last point. */
export function planPath(x: number, y: number, heading: number, points: readonly (readonly [number, number])[], forwards: boolean, endHeading: number | null, speed: number, limits: Limits, dt = 0.01): State[] {
  const kept = merged(x, y, points);
  if (points.length && !kept.length) {
    // nowhere to go but the last fraction of an inch: no curve for that
    const [tx, ty] = points[points.length - 1];
    return [{ ...still(), x: tx, y: ty, heading: endHeading ?? heading }];
  }
  return profile(eased(pathSamples(x, y, heading, kept, forwards, endHeading, limits.c2)), forwards, speed, limits, dt);
}

/** The points a path from (x, y) goes through: those that aren't as good as at the one before
 * (MERGE) or, at the start, where the robot stands already (MERGE_START). Its last point always
 * counts: the ones just before it go instead. None are left if that's as good as where the robot
 * stands. */
export function merged(x: number, y: number, points: readonly (readonly [number, number])[]): (readonly [number, number])[] {
  const q: (readonly [number, number])[] = [[x, y]];
  const apart = (p: readonly [number, number]) => distance(q[q.length - 1][0], q[q.length - 1][1], p[0], p[1]);
  for (const p of points.slice(0, -1)) if (apart(p) >= (q.length < 2 ? MERGE_START : MERGE)) q.push(p);
  if (points.length) {
    const target = points[points.length - 1];
    while (q.length > 1 && apart(target) < MERGE) q.pop();
    if (apart(target) >= MERGE) q.push(target);
  }
  return q.slice(1);
}

/** A path that's followed as it's drawn, whatever speed it's driven at: the curve FBLib's
 * curveThrough() makes for its motions along a path (Path.cpp; tests/test_fblib.py holds this to
 * its numbers). It sets off from (x, y) the way `travel` points (radians counter-clockwise from
 * +x) and ends the way `endTravel` does, or (null) its last stretch: the way it goes, a place
 * about every quarter inch, not the way a robot that backs along it faces. `smooth`: its C² one.
 * `merge`: false for an FBLib from before points that nearly coincide were one (`merged`), whose
 * path goes through each. */
export function pathPoints(x: number, y: number, travel: number, points: readonly (readonly [number, number])[], endTravel: number | null, smooth = false, merge = true): { x: number; y: number; heading: number; s: number; curvature: number }[] {
  return pathSamples(x, y, travel, merge ? merged(x, y, points) : points, true, endTravel, smooth);
}

/** The path's samples, about STEP inches apart (see `planPath`). */
function pathSamples(x: number, y: number, heading: number, points: readonly (readonly [number, number])[], forwards: boolean, endHeading: number | null, c2 = false): Sample[] {
  const q: [number, number][] = [[x, y]];
  for (const p of points) {
    const last = q[q.length - 1];
    if (distance(last[0], last[1], p[0], p[1]) > 1e-6) q.push([p[0], p[1]]);
  }
  const travel = heading + (forwards ? 0 : PI);
  if (q.length < 2) return [{ s: 0, x, y, heading: travel, curvature: 0 }];
  const m = q.length - 1; // pieces, each a cubic Hermite curve
  const first = distance(q[0][0], q[0][1], q[1][0], q[1][1]);
  const tangent: [number, number][] = [[Math.cos(travel) * first, Math.sin(travel) * first]];
  for (let i = 1; i < m; i++) tangent.push([(q[i + 1][0] - q[i - 1][0]) / 2, (q[i + 1][1] - q[i - 1][1]) / 2]);
  if (endHeading === null) {
    tangent.push([q[m][0] - q[m - 1][0], q[m][1] - q[m - 1][1]]);
  } else {
    const last = distance(q[m - 1][0], q[m - 1][1], q[m][0], q[m][1]);
    const end = endHeading + (forwards ? 0 : PI);
    tangent.push([Math.cos(end) * last, Math.sin(end) * last]);
  }
  let length = new Array<number>(m).fill(1); // what each piece's tangents are per: C²'s are per inch
  if (c2) {
    // Clamped cubic spline over the straight distance between its points (over their number, a
    // short piece between long ones would loop): solve for the interior tangents.
    length = length.map((_, i) => distance(q[i][0], q[i][1], q[i + 1][0], q[i + 1][1]));
    for (const j of [0, 1]) {
      tangent[0][j] /= length[0];
      tangent[m][j] /= length[m - 1];
    }
    const upper = new Array<number>(m).fill(0);
    for (let i = 1; i < m; ++i) {
      const before = length[i - 1], after = length[i];
      const scale = 1 / (2 * (before + after) - after * upper[i - 1]);
      upper[i] = before * scale;
      for (const j of [0, 1])
        tangent[i][j] = (3 * ((after / before) * (q[i][j] - q[i - 1][j]) + (before / after) * (q[i + 1][j] - q[i][j])) - after * tangent[i - 1][j]) * scale;
    }
    for (let i = m - 1; i > 0; --i) {
      for (const j of [0, 1]) tangent[i][j] -= upper[i] * tangent[i + 1][j];
    }
  }
  const path: Sample[] = [];
  let s = 0;
  let previous = travel;
  for (let i = 0; i < m; i++) {
    const [p0x, p0y] = q[i];
    const [p1x, p1y] = q[i + 1];
    const [m0x, m0y] = tangent[i].map((v) => v * length[i]);
    const [m1x, m1y] = tangent[i + 1].map((v) => v * length[i]);
    const count = Math.max(4, Math.ceil(distance(p0x, p0y, p1x, p1y) / STEP));
    for (let k = i === 0 ? 0 : 1; k <= count; k++) {
      const u = k / count;
      const u2 = u * u;
      const u3 = u2 * u;
      const h00 = 2 * u3 - 3 * u2 + 1;
      const h10 = u3 - 2 * u2 + u;
      const h01 = -2 * u3 + 3 * u2;
      const h11 = u3 - u2;
      const d00 = 6 * u2 - 6 * u;
      const d10 = 3 * u2 - 4 * u + 1;
      const d01 = -6 * u2 + 6 * u;
      const d11 = 3 * u2 - 2 * u;
      const e00 = 12 * u - 6;
      const e10 = 6 * u - 4;
      const e01 = -12 * u + 6;
      const e11 = 6 * u - 2;
      const px = h00 * p0x + h10 * m0x + h01 * p1x + h11 * m1x;
      const py = h00 * p0y + h10 * m0y + h01 * p1y + h11 * m1y;
      const dx = d00 * p0x + d10 * m0x + d01 * p1x + d11 * m1x;
      const dy = d00 * p0y + d10 * m0y + d01 * p1y + d11 * m1y;
      const ex = e00 * p0x + e10 * m0x + e01 * p1x + e11 * m1x;
      const ey = e00 * p0y + e10 * m0y + e01 * p1y + e11 * m1y;
      const rate = Math.sqrt(dx * dx + dy * dy);
      const h = rate > 1e-12 ? previous + wrap(Math.atan2(dy, dx) - previous) : previous;
      const bend = rate > 1e-12 ? (dx * ey - dy * ex) / (rate * rate * rate) : 0;
      if (path.length) s += distance(path[path.length - 1].x, path[path.length - 1].y, px, py);
      path.push({ s, x: px, y: py, heading: h, curvature: bend });
      previous = h;
    }
  }
  return path;
}
