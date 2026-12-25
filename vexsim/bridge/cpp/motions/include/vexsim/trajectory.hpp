// vexsim's motions (vexsim/motions.hpp): how they plan where to go. An arc, or a smooth path
// through points, timed on a speed profile that keeps each side's wheels, the robot's speeding
// up and slowing down, and its turning at speed within limits. Plain C++17, nothing of PROS or
// LemLib's, so it can be tried anywhere. vexsim's Python (vexsim/algorithms/control/
// trajectory.py) and its autonomous maker plan the same way, step for step.
//
// Inches, seconds, and headings in radians counter-clockwise from +x (LemLib's own convention
// is degrees clockwise from +y: vexsim/motions.hpp turns one into the other).
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace vexsim {

/** A moment of a planned motion: when (s), how far along its way (in), where (in, and the robot's
 * heading), how fast it goes (forward speed, negative when it drives backwards, in/s; turning,
 * rad/s) and how fast that changes (in/s^2, rad/s^2). */
struct State {
	double t = 0, s = 0, x = 0, y = 0, heading = 0, v = 0, omega = 0, a = 0, alpha = 0;
};

/** What a plan keeps to: the fastest either side's wheels may go, how fast the robot may speed
 * up and slow down along its way, how hard it may turn at speed (speed squared times
 * curvature), and how far apart its left and right wheels are. */
struct Limits {
	double maxVelocity = 60;      // in/s
	double maxAccel = 120;        // in/s^2
	double maxLateralAccel = 60;  // in/s^2
	double trackWidth = 12;       // in
	double maxLead = 2;           // in, tracking clock starts slowing at this lag
	double maxVolts = 10.5;
	double maxDrop = 5;  // volts over the motors' back EMF: more draws too much current
	double kS = 0, kV = 0, kA = 0, kT = 0;
	double startVelocity = 0, endVelocity = 0;  // unsigned in/s
	bool c2 = false;
};

struct Waypoint {
	double x = 0, y = 0;
};

using Trajectory = std::vector<State>;

// Finite-horizon discrete LQR for the unicycle error in the moving body
// frame (metres, radians). One row pair per trajectory sample. No solver
// or heap allocation in the tracker loop.
struct Gain {
	double vx, vy, vh, wx, wy, wh;
	double v, w;  // and what the slide still to come asks for, with no error yet (m/s, rad/s)
};

/** The gains for a robot that slides as it turns: on omni wheels it turns about a point `pivot`
 * inches ahead of its odometry's in a hard bend, so that one goes sideways, outwards, by that
 * much for each radian. The regulator knows (its steering slides it too), and gets ready for the
 * slide the plan itself brings. A bend is hard from `hardest` in/s^2 of turning at speed, and the
 * slide lasts as long as it goes on turning that way. Braking puts the weight on the wheels in
 * front, and the point further ahead: by half as much again when it brakes as hard as it can. */
inline std::vector<Gain> ltvGains(const Trajectory& plan, double pivot = 0, double hardest = 0) {
	std::vector<Gain> gains(plan.size());
	if (plan.empty()) return gains;
	std::vector<double> slide(plan.size());  // metres, for each radian
	double turning = 0, hard = 0;
	for (std::size_t i = 0; i < plan.size(); ++i) {
		const auto& s = plan[i];
		if (s.omega * turning <= 0) hard = 0;  // it turns the other way now
		turning = s.omega;
		hard = std::max(hard, hardest > 0 ? std::min(1.0, std::fabs(s.v * s.omega) / hardest) : 1.0);
		const double way = s.v < 0 ? -1 : 1, braking = std::clamp(-s.a * way / 160, 0.0, 1.0);  // of 0.4 g
		slide[i] = way * pivot * .0254 * hard * (1 + braking / 2);
	}
	// Diagonal state cost (forward, cross-track, heading), input cost I. Where it
	// ends counts for more than how it gets there, and sideways most: nothing
	// after the plan puts that right in passing.
	constexpr double qx = 25, qy = 196, qh = 12;
	double xx = qx * .25, xy = 0, xh = 0, yy = qy * 4, yh = 0, hh = qh * .25;
	double ox = 0, oy = 0, oh = 0;  // the cost's part that's linear in the error
	for (std::size_t i = plan.size() - 1; i > 0; --i) {
		const auto& s = plan[i - 1];
		const double dt = plan[i].t - s.t, p = slide[i - 1];
		const double w = dt * s.omega, v = dt * s.v * .0254;
		// A = [1 w 0; -w 1 v; 0 0 1], B = dt [e_x, e_heading - p e_y], and
		// the plan's own turning adds p w to the error sideways.
		// Cancel dt from (dt I + B' P B)^-1 B' before the 2x2 solve.
		const double a = 1 + dt * xx, b = dt * (xh - p*xy), d = 1 + dt * (hh - 2*p*yh + p*p*yy);
		const double inv = 1 / (a * d - b * b);
		const double r = xy - w * yy, t = yy + w * xy, z = yh + v * yy;
		const double f = xx - w * xy, g = xy + w * xx, h = xh + v * xy;
		const double j = xh - w * yh - p * r, k = yh + w * xh - p * t, l = hh + v * yh - p * z;
		const double ex = ox + p*w*xy, ey = oy + p*w*yy, eh = oh + p*w*yh, m = eh - p * ey;
		const Gain u{(d*f-b*j)*inv, (d*g-b*k)*inv, (d*h-b*l)*inv,
		             (a*j-b*f)*inv, (a*k-b*g)*inv, (a*l-b*h)*inv, (d*ex-b*m)*inv, (a*m-b*ex)*inv};
		gains[i - 1] = u;
		ox = ex - w*ey - dt * (u.vx*ex + u.wx*m);
		oy = ey + w*ex - dt * (u.vy*ex + u.wy*m);
		oh = eh + v*ey - dt * (u.vh*ex + u.wh*m);
		// P = dt Q + A' P A - (B' P A)' K. Store only its upper triangle.
		const double q = hh + v * yh;
		xx = f - w*r + dt * (qx - f*u.vx - j*u.wx);
		xy = g - w*t - dt * (f*u.vy + j*u.wy);
		xh = h - w*z - dt * (f*u.vh + j*u.wh);
		yy = t + w*g + dt * (qy - g*u.vy - k*u.wy);
		yh = z + w*h - dt * (g*u.vh + k*u.wh);
		hh = q + v*z + dt * (qh - h*u.vh - l*u.wh);
	}
	return gains;
}

/** The same regulator for a straight line that never ends, driven at `speed` in/s. */
inline Gain straightGain(double speed) {
	const double wy = 14;  // the roots of ltvGains' costs
	return {5, 0, 0, 0, speed < 0 ? -wy : wy, std::sqrt(12 + 2 * wy * std::fabs(speed) * .0254), 0, 0};
}

namespace trajectory_detail {

constexpr double PI = 3.14159265358979323846;
constexpr double STEP = 0.25;  // inches between the samples a path is timed at
constexpr double MERGE = 0.5;        // inches: a point nearer than this to the one before is the same point
constexpr double MERGE_START = 1.5;  // ...and one nearer than this to where the robot stands: it's there
constexpr double EASE = 1;            // inches either way that a path's bend is averaged over
constexpr double MOST_STATES = 6000;  // a minute's: a longer plan has them further apart
constexpr double SAME_TIME = 1e-9;    // s: a state this near the end is the end, however the last bit rounds
constexpr double TURNING = 0.15;     // rad/s: turning faster than this, the scrub is all there

/** A point of a path: how far along it (in), where, which way it goes, and how it bends
 * (radians per inch, counter-clockwise positive). */
struct Sample {
	double s, x, y, heading, curvature;
};

inline double wrap(double angle) {  // into (-pi, pi]
	angle = std::fmod(angle + PI, 2 * PI);
	if (angle <= 0) angle += 2 * PI;
	return angle - PI;
}

inline double distance(double x0, double y0, double x1, double y1) {
	return std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
}

/** The path's samples, with how it bends averaged over EASE either way. Where two of its pieces
 * join, the bend jumps from one sample to the next. No robot's turning can, and a plan that
 * keeps its wheels within their volts would all but stop there. */
inline std::vector<Sample> eased(const std::vector<Sample>& path) {
	const std::size_t n = path.size();
	if (n < 3) return path;
	std::vector<double> turned(n, 0.0);  // up to each sample (radians)
	for (std::size_t j = 1; j < n; j++)
		turned[j] = turned[j - 1] + (path[j].curvature + path[j - 1].curvature) / 2 * (path[j].s - path[j - 1].s);
	std::size_t i = 1, k = 1;  // the samples just past either end of the stretch
	auto upTo = [&](double s, std::size_t& j) {
		while (j < n - 1 && path[j].s <= s) j++;
		const Sample &p = path[j - 1], &q = path[j];
		const double ds = q.s - p.s, f = ds > 1e-12 ? (s - p.s) / ds : 0.0;
		return turned[j - 1] + (p.curvature + (p.curvature + f * (q.curvature - p.curvature))) / 2 * (s - p.s);
	};
	std::vector<Sample> out = path;
	for (std::size_t j = 1; j + 1 < n; j++) {
		const double s = path[j].s, reach = std::min(EASE, std::min(s - path[0].s, path[n - 1].s - s));
		if (reach > 1e-9) {
			const double from = upTo(s - reach, i), to = upTo(s + reach, k);
			out[j].curvature = (to - from) / (2 * reach);
		}
	}
	return out;
}

/** The path's samples timed: as fast as the limits let it go at each sample, with the states every `dt` seconds (and at the end). */
inline Trajectory profile(const std::vector<Sample>& path, bool forwards, double speed, const Limits& limits,
                          double dt) {
	const std::size_t n = path.size();
	const double side = forwards ? 1.0 : -1.0;
	if (n < 2) {
		State still;
		if (n == 1) {
			still.x = path[0].x;
			still.y = path[0].y;
			still.heading = path[0].heading - (forwards ? 0 : PI);
		}
		return {still};
	}
	std::vector<double> v(n), t(n, 0.0), accel(n, 0.0);
	for (std::size_t j = 0; j < n; j++) {
		double bend = std::fabs(path[j].curvature);
		double cap = std::min(speed, limits.maxVelocity / (1 + bend * limits.trackWidth / 2));
		if (bend > 1e-9) cap = std::min(cap, std::sqrt(limits.maxLateralAccel / bend));
		v[j] = cap;
	}
	const double half = limits.trackWidth / 2, budget = limits.maxVolts - limits.kS - limits.kT;
	if (!(budget > 0)) return {};  // no volts left to drive with
	// Bound both wheels including the curvature derivative throughout each
	// interval. For the faster end w and slower u, |a| = (w²-u²)/(2 ds).
	// Two budgets: the volts a side gets, and those of them over its back EMF
	// (kV v), which drive its current. Friction takes its share of the second too,
	// scrub only in a bend. A drive that scrubs hard always keeps a volt to go with.
	auto reach = [&](std::size_t j, double u = -1.0) {
		const Sample &p = path[j - 1], &q = path[j];
		double ds = q.s - p.s, cap = HUGE_VAL;
		if (ds <= 1e-12) return u < 0 ? cap : u;
		double bend = std::max(std::fabs(p.curvature), std::fabs(q.curvature)), g = 1 + half * bend;
		double a = limits.kA * half * std::fabs(q.curvature - p.curvature) / ds;
		double scrub = limits.kT * std::tanh(bend * std::max(v[j - 1], v[j]) / TURNING);
		double b = limits.kV * g, c = budget, d = std::max(1.0, limits.maxDrop - limits.kS - scrub);
		if (u >= 0) {
			double r = limits.kA * g / (2 * ds);
			a += r;
			c += r * u * u;
			d += r * u * u;
			cap = std::sqrt(u * u + 2 * limits.maxAccel * ds);
		}
		if (a > 0 || b > 0) cap = std::min(cap, 2 * c / (b + std::sqrt(b * b + 4 * a * c)));
		if (a > 0) cap = std::min(cap, std::sqrt(d / a));
		return cap;
	};
	v.front() = std::min(v.front(), std::max(0.0, limits.startVelocity));
	v.back() = std::min(v.back(), std::max(0.0, limits.endVelocity));
	for (std::size_t j = 1; j < n; ++j) {
		double cap = reach(j);  // coasting, both adjacent intervals
		v[j - 1] = std::min(v[j - 1], cap);
		v[j] = std::min(v[j], cap);
	}
	for (std::size_t j = 1; j < n; ++j) v[j] = std::min(v[j], reach(j, v[j - 1]));
	for (std::size_t j = n - 1; j > 0; --j) v[j - 1] = std::min(v[j - 1], reach(j, v[j]));
	for (std::size_t j = 1; j < n; j++) {
		double ds = path[j].s - path[j - 1].s;
		double sum = v[j] + v[j - 1];
		t[j] = t[j - 1] + (sum > 1e-12 ? 2 * ds / sum : 0.0);
		accel[j] = ds > 1e-12 ? (v[j] * v[j] - v[j - 1] * v[j - 1]) / (2 * ds) : 0.0;
	}
	Trajectory states;
	const double end = t[n - 1];
	dt = std::max(dt, end / MOST_STATES);
	std::size_t j = 1;  // the samples j - 1 and j bracket the time
	for (long k = 0;; k++) {
		double time = k * dt;
		if (time > end - SAME_TIME) time = end;
		while (j < n - 1 && t[j] < time + SAME_TIME) j++;  // (at a sample, what comes after it)
		double tau = time - t[j - 1];
		double s = path[j - 1].s + v[j - 1] * tau + 0.5 * accel[j] * tau * tau;
		s = std::max(path[j - 1].s, std::min(path[j].s, s));
		double speedNow = std::max(0.0, v[j - 1] + accel[j] * tau);
		double ds = path[j].s - path[j - 1].s;
		double f = ds > 1e-12 ? (s - path[j - 1].s) / ds : 0.0;
		const Sample& p = path[j - 1];
		const Sample& q = path[j];
		State state;
		state.t = time;
		state.s = s;
		state.x = p.x + f * (q.x - p.x);
		state.y = p.y + f * (q.y - p.y);
		state.heading = p.heading + f * (q.heading - p.heading) - (forwards ? 0 : PI);
		double curvature = p.curvature + f * (q.curvature - p.curvature);
		if (time >= end) speedNow = v.back();
		double a = time >= end ? 0.0 : accel[j];
		double slope = ds > 1e-12 ? (q.curvature - p.curvature) / ds : 0.0;
		state.v = side * speedNow;
		state.omega = curvature * speedNow;
		state.a = side * a;
		state.alpha = curvature * a + slope * speedNow * speedNow;
		states.push_back(state);
		if (time >= end) break;
	}
	return states;
}

}  // namespace trajectory_detail

/** An arc from (x, y), facing `heading`: `radius` inches, turning the robot `turn` radians
 * (counter-clockwise positive), driving forwards or backwards, at most `speed` in/s. */
inline Trajectory planArc(double x, double y, double heading, double radius, double turn, bool forwards, double speed,
                          const Limits& limits, double dt = 0.01) {
	using namespace trajectory_detail;
	const double length = std::fabs(radius * turn);
	const int count = std::max(2, static_cast<int>(std::ceil(length / STEP)));
	const double travel = heading + (forwards ? 0 : PI);  // the way it goes
	const double bend = length > 1e-12 ? turn / length : 0.0;
	std::vector<Sample> path;
	for (int i = 0; i <= count; i++) {
		double s = length * i / count;
		double h = travel + bend * s;
		double px = x + s * std::cos(travel), py = y + s * std::sin(travel);
		if (std::fabs(bend) > 1e-12) {
			px = x + (std::sin(h) - std::sin(travel)) / bend;
			py = y - (std::cos(h) - std::cos(travel)) / bend;
		}
		path.push_back({s, px, py, h, bend});
	}
	return profile(path, forwards, speed, limits, dt);
}

/** A smooth path from (x, y), facing `heading`, through `points`: it sets off the way the robot
 * faces (backwards: the way it faces away from), bends through each point (a Catmull-Rom curve's
 * tangent there), and ends facing `endHeading` (radians, the robot's), or, if that's NaN, the
 * way the last stretch goes. At most `speed` in/s.
 *
 * Points that all but coincide are one point (MERGE, MERGE_START): a curve between two of them would
 * be a tight little loop, driven at a crawl. The path always ends at its last point. */
inline Trajectory planPath(double x, double y, double heading, const std::vector<Waypoint>& points, bool forwards,
                           double endHeading, double speed, const Limits& limits, double dt = 0.01) {
	using namespace trajectory_detail;
	std::vector<Waypoint> q{{x, y}};
	auto apart = [&q](const Waypoint& p) { return distance(q.back().x, q.back().y, p.x, p.y); };
	for (std::size_t i = 0; i + 1 < points.size(); i++)
		if (apart(points[i]) >= (q.size() < 2 ? MERGE_START : MERGE)) q.push_back(points[i]);
	const double travel = heading + (forwards ? 0 : PI);
	if (points.empty()) return profile({{0, x, y, travel, 0}}, forwards, speed, limits, dt);
	const Waypoint& target = points.back();
	while (q.size() > 1 && apart(target) < MERGE) q.pop_back();
	if (apart(target) < MERGE) {  // nowhere to go but the last fraction of an inch: no curve for that
		const double way = std::isnan(endHeading) ? travel : endHeading + (forwards ? 0 : PI);
		return profile({{0, target.x, target.y, way, 0}}, forwards, speed, limits, dt);
	}
	q.push_back(target);
	const std::size_t m = q.size() - 1;  // pieces, each a cubic Hermite curve
	std::vector<Waypoint> tangent(q.size());
	double first = distance(q[0].x, q[0].y, q[1].x, q[1].y);
	tangent[0] = {std::cos(travel) * first, std::sin(travel) * first};
	for (std::size_t i = 1; i < m; i++)
		tangent[i] = {(q[i + 1].x - q[i - 1].x) / 2, (q[i + 1].y - q[i - 1].y) / 2};
	if (std::isnan(endHeading)) {
		tangent[m] = {q[m].x - q[m - 1].x, q[m].y - q[m - 1].y};
	} else {
		double last = distance(q[m - 1].x, q[m - 1].y, q[m].x, q[m].y);
		double end = endHeading + (forwards ? 0 : PI);
		tangent[m] = {std::cos(end) * last, std::sin(end) * last};
	}
	std::vector<double> length(m, 1.0);  // what each piece's tangents are per: C²'s are per inch
	if (limits.c2) {
		// Clamped cubic spline over the straight distance between its points (over their number, a
		// short piece between long ones would loop): a tridiagonal solve for the interior tangents.
		for (std::size_t i = 0; i < m; ++i) length[i] = distance(q[i].x, q[i].y, q[i + 1].x, q[i + 1].y);
		tangent[0] = {tangent[0].x / length[0], tangent[0].y / length[0]};
		tangent[m] = {tangent[m].x / length[m - 1], tangent[m].y / length[m - 1]};
		std::vector<double> upper(m);
		for (std::size_t i = 1; i < m; ++i) {
			const double before = length[i - 1], after = length[i];
			const double r = 1 / (2 * (before + after) - after * upper[i - 1]);
			auto known = [&](double p, double at, double n, double last) {
				return (3 * (after / before * (at - p) + before / after * (n - at)) - after * last) * r;
			};
			upper[i] = before * r;
			tangent[i] = {known(q[i - 1].x, q[i].x, q[i + 1].x, tangent[i - 1].x),
			              known(q[i - 1].y, q[i].y, q[i + 1].y, tangent[i - 1].y)};
		}
		for (std::size_t i = m - 1; i > 0; --i) {
			tangent[i].x -= upper[i] * tangent[i + 1].x;
			tangent[i].y -= upper[i] * tangent[i + 1].y;
		}
	}
	std::vector<Sample> path;
	double s = 0, previous = travel;
	for (std::size_t i = 0; i < m; i++) {
		const Waypoint &p0 = q[i], &p1 = q[i + 1];
		const Waypoint m0{tangent[i].x * length[i], tangent[i].y * length[i]};
		const Waypoint m1{tangent[i + 1].x * length[i], tangent[i + 1].y * length[i]};
		int count = std::max(4, static_cast<int>(std::ceil(distance(p0.x, p0.y, p1.x, p1.y) / STEP)));
		for (int k = i == 0 ? 0 : 1; k <= count; k++) {
			double u = static_cast<double>(k) / count, u2 = u * u, u3 = u2 * u;
			double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
			double d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1, d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;
			double e00 = 12 * u - 6, e10 = 6 * u - 4, e01 = -12 * u + 6, e11 = 6 * u - 2;
			double px = h00 * p0.x + h10 * m0.x + h01 * p1.x + h11 * m1.x;
			double py = h00 * p0.y + h10 * m0.y + h01 * p1.y + h11 * m1.y;
			double dx = d00 * p0.x + d10 * m0.x + d01 * p1.x + d11 * m1.x;
			double dy = d00 * p0.y + d10 * m0.y + d01 * p1.y + d11 * m1.y;
			double ex = e00 * p0.x + e10 * m0.x + e01 * p1.x + e11 * m1.x;
			double ey = e00 * p0.y + e10 * m0.y + e01 * p1.y + e11 * m1.y;
			double rate = std::sqrt(dx * dx + dy * dy);
			double h = rate > 1e-12 ? previous + wrap(std::atan2(dy, dx) - previous) : previous;
			double bend = rate > 1e-12 ? (dx * ey - dy * ex) / (rate * rate * rate) : 0.0;
			if (!path.empty()) s += distance(path.back().x, path.back().y, px, py);
			path.push_back({s, px, py, h, bend});
			previous = h;
		}
	}
	return profile(eased(path), forwards, speed, limits, dt);
}

/** Where a plan has the robot `time` seconds in: between the states either side, or the first
 * or last. */
inline State sample(const Trajectory& plan, double time) {
	if (plan.empty()) return State{};
	if (time <= plan.front().t) return plan.front();
	if (time >= plan.back().t) return plan.back();
	std::size_t i = std::upper_bound(plan.begin(), plan.end(), time,
	                                 [](double t, const State& s) { return t < s.t; }) -
	                plan.begin();
	const State &p = plan[i - 1], &q = plan[i];
	double f = q.t > p.t ? (time - p.t) / (q.t - p.t) : 0.0;
	State s;
	s.t = time;
	s.s = p.s + f * (q.s - p.s);
	s.x = p.x + f * (q.x - p.x);
	s.y = p.y + f * (q.y - p.y);
	s.heading = p.heading + f * (q.heading - p.heading);
	s.v = p.v + f * (q.v - p.v);
	s.omega = p.omega + f * (q.omega - p.omega);
	s.a = p.a + f * (q.a - p.a);
	s.alpha = p.alpha + f * (q.alpha - p.alpha);
	return s;
}

}  // namespace vexsim
