// vexsim's motions for a LemLib 0.5 chassis (vexsim/motions.hpp).
#include "vexsim/motions.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>

#include "pros/error.h"
#include "pros/rtos.hpp"
#ifdef VEXSIM
#include "vexsim/sim.hpp"
#endif

namespace vexsim {
namespace {

constexpr double PI = 3.14159265358979323846;
constexpr double M_PER_IN = 0.0254;  // RAMSETE's gains are in SI units
using trajectory_detail::TURNING;
constexpr std::uint32_t HANDOVER_MS = 50;  // how long a chained motion's exit waits for the next one
constexpr std::uint32_t REACTION_MS = 20;  // and how long until a motor's voltage shows what it was told

// LemLib keeps its chassis' motion queue, and the drivetrain it drives, protected: a class
// derived from the chassis may name them, and the pointers to members it makes work on any
// chassis.
struct Access : lemlib::Chassis {
	static void request(lemlib::Chassis& c) { (c.*&Access::requestMotionStart)(); }
	static void release(lemlib::Chassis& c) { (c.*&Access::endMotion)(); }
	static bool running(lemlib::Chassis& c) { return c.*&Access::motionRunning; }
	static float& travelled(lemlib::Chassis& c) { return c.*&Access::distTraveled; }
	static lemlib::Drivetrain& wheels(lemlib::Chassis& c) { return c.*&Access::drivetrain; }
};

double radians(double degrees) { return degrees * PI / 180; }

// LemLib's theta (degrees clockwise from +y) as vexsim/trajectory.hpp has headings
double standard(double theta) { return PI / 2 - radians(theta); }

double top_speed(const lemlib::Drivetrain& d) {  // in/s, at full power
	return d.rpm * PI * d.wheelDiameter / 60;
}

// How fast a side's wheels go (in/s): its motors' mean, each geared as the drivetrain's rpm
// says (NaN if none of them answers)
double wheel_speed(pros::MotorGroup& motors, const lemlib::Drivetrain& d) {
	std::vector<double> rpm = motors.get_actual_velocity_all();
	std::vector<pros::MotorGears> gears = motors.get_gearing_all();
	double sum = 0;
	int count = 0;
	for (std::size_t k = 0; k < rpm.size() && k < gears.size(); k++) {
		double cartridge = gears[k] == pros::MotorGears::red     ? 100
		                   : gears[k] == pros::MotorGears::green ? 200
		                   : gears[k] == pros::MotorGears::blue  ? 600
		                                                         : 0;
		if (cartridge == 0 || !std::isfinite(rpm[k]) || rpm[k] == PROS_ERR_F) continue;
		sum += rpm[k] * d.rpm / cartridge;
		count++;
	}
	return count ? sum / count * PI * d.wheelDiameter / 60 : NAN;
}

}  // namespace

Limits Motions::limits() const {
	const lemlib::Drivetrain& d = Access::wheels(chassis);
	Limits l;
	l.maxVelocity = drive.maxVelocity > 0 ? drive.maxVelocity : 0.8 * top_speed(d);
	l.maxAccel = drive.maxAccel > 0 ? drive.maxAccel : 120;
	l.maxLateralAccel = drive.maxLateralAccel > 0 ? drive.maxLateralAccel : 20;
	l.trackWidth = d.trackWidth;
	l.maxLead = drive.maxLead;
	l.kV = drive.kV > 0 ? drive.kV : 12 / top_speed(d);
	l.kA = drive.kA;
	l.kS = drive.kS;
	l.kT = drive.kT;
	return l;
}

const char* MotionResult::name() const {
	switch (status) {
		case MotionStatus::SETTLED: return "SETTLED";
		case MotionStatus::PASSED: return "PASSED";
		case MotionStatus::STALLED: return "STALLED";
		case MotionStatus::TIMEOUT: return "TIMEOUT";
		case MotionStatus::CANCELLED: return "CANCELLED";
		case MotionStatus::IMPOSSIBLE: return "IMPOSSIBLE";
		default: return "RUNNING";
	}
}

MotionResult Motions::last() const {
	std::lock_guard<pros::Mutex> lock(history->mutex);
	return history->result;
}

MotionResult Motions::finish(MotionResult result, bool passing) {
	const lemlib::Drivetrain& d = Access::wheels(chassis);
	const bool rolling = passing && result.status == MotionStatus::PASSED;
	if (!rolling) {
		d.leftMotors->brake();
		d.rightMotors->brake();
	}
	std::uint32_t mine;
	{
		std::lock_guard<pros::Mutex> lock(history->mutex);
		history->result = result;
		mine = history->count;
	}
	if (onEnd) onEnd(result);
	Access::travelled(chassis) = -1;
	Access::release(chassis);
	if (rolling) {
		// It's left moving for the motion after it. If none takes over, it's stopped: the motors would
		// go on with the last thing they were told, which cancelAllMotions() doesn't change either.
		const std::int32_t left = d.leftMotors->get_voltage(), right = d.rightMotors->get_voltage();
		pros::Task task([&chassis = chassis, history = history, mine, left, right] {
			const lemlib::Drivetrain& d = Access::wheels(chassis);
			auto same = [](std::int32_t now, std::int32_t then) { return std::abs(now - then) < 700; };
			for (const bool sure : {false, true}) {
				pros::delay(sure ? REACTION_MS : HANDOVER_MS);
				std::lock_guard<pros::Mutex> lock(history->mutex);
				if (history->count != mine || Access::running(chassis)) return;  // vexsim's motion, or LemLib's
				if (!same(d.leftMotors->get_voltage(), left) || !same(d.rightMotors->get_voltage(), right))
					return;  // the code drives it itself
				if (!sure) continue;  // it may just have begun to
				d.leftMotors->brake();
				d.rightMotors->brake();
			}
		});
	}
	return result;
}

MotionResult Motions::settle(double x, double y, SettleParams params) {
	Access::request(chassis);
	if (!Access::running(chassis)) return finish({MotionStatus::CANCELLED});
	State goal;
	goal.x = x;
	goal.y = y;
	return follow({goal}, params.timeoutMs, true, false, NAN, NAN, true, params);
}

template <class Params>
static void configure(Limits& l, const Params& p, lemlib::Drivetrain& d) {
	if (p.maxAccel > 0) l.maxAccel = p.maxAccel;
	if (p.maxLateralAccel > 0) l.maxLateralAccel = p.maxLateralAccel;
	l.maxVolts = p.maxVolts;
	l.c2 = p.c2;
	l.endVelocity = p.endVelocity;
	if (std::isfinite(p.startVelocity)) l.startVelocity = p.startVelocity;
	else {
		double mean = (wheel_speed(*d.leftMotors, d) + wheel_speed(*d.rightMotors, d)) / 2;
		l.startVelocity = std::isfinite(mean) ? std::max(0.0, p.forwards ? mean : -mean) : 0;
	}
}

// A plan is settled facing the way it ends
static SettleParams ending(const Trajectory& plan) {
	SettleParams params;
	if (!plan.empty()) params.heading = 90 - plan.back().heading * 180 / PI;
	return params;
}

MotionResult Motions::moveArc(float radius, float degrees, int timeout, ArcParams params, bool async) {
	Access::request(chassis);  // after the motions before it, as LemLib's own motions wait
	if (!Access::running(chassis)) return finish({MotionStatus::CANCELLED});  // cancelled while it waited
	if (async) {  // as LemLib does it: a task of its own, started while the queue is held
		Motions self = *this;
		pros::Task task([self, radius, degrees, timeout, params]() mutable {
			self.moveArc(radius, degrees, timeout, params, false);
		});
		Access::release(chassis);
		pros::delay(10);  // one-time queue handoff, outside the tracking loop
		return {};
	}
	Limits l = limits();
	configure(l, params, Access::wheels(chassis));
	double speed = params.maxVelocity > 0 ? params.maxVelocity : l.maxVelocity;
	lemlib::Pose p = chassis.getPose(true, true);  // radians, counter-clockwise from +x
	const Trajectory plan = planArc(p.x, p.y, p.theta, std::fabs(radius), -radians(degrees), params.forwards, speed, l);
	return follow(plan, timeout, params.settle, params.timeScaling, params.bBar, params.zeta, params.ltv, ending(plan));
}

MotionResult Motions::ramsete(const std::vector<Waypoint>& points, int timeout, PathParams params, bool async) {
	Access::request(chassis);
	if (!Access::running(chassis)) return finish({MotionStatus::CANCELLED});
	if (async) {
		Motions self = *this;
		std::vector<Waypoint> copy = points;
		pros::Task task([self, copy, timeout, params]() mutable { self.ramsete(copy, timeout, params, false); });
		Access::release(chassis);
		pros::delay(10);
		return {};
	}
	Limits l = limits();
	configure(l, params, Access::wheels(chassis));
	double speed = params.maxVelocity > 0 ? params.maxVelocity : l.maxVelocity;
	double end = std::isnan(params.endHeading) ? std::nan("") : standard(params.endHeading);
	lemlib::Pose p = chassis.getPose(true, true);
	const Trajectory plan = planPath(p.x, p.y, p.theta, points, params.forwards, end, speed, l);
	return follow(plan, timeout, params.settle, params.timeScaling, params.bBar, params.zeta, params.ltv, ending(plan));
}

// A true time window, including a fractional oldest segment if a tick was late.
// Accumulate travel rather than displacement so reversing cannot masquerade as rest.
namespace {
class Travel {
	struct Tick { std::uint32_t ms; double distance; };
	std::deque<Tick> ticks{{0, 0}};
	double total = 0;
	public:
	double update(std::uint32_t ms, double distance) {
		total += distance;
		if (ticks.back().ms == ms) ticks.back().distance = total;
		else ticks.push_back({ms, total});
		if (ms < 30) return ms ? total * 1000 / ms : 0;
		while (ticks.size() > 1 && ticks[1].ms <= ms - 30) ticks.pop_front();
		const Tick& a = ticks[0];
		const Tick& b = ticks[1];
		const double fraction = double(ms - 30 - a.ms) / (b.ms - a.ms);
		return (total - a.distance - fraction * (b.distance - a.distance)) / 0.030;
	}
};

struct Window {
	std::uint32_t since = 0;
	bool active = false;
	bool held(bool inside, std::uint32_t now, std::uint32_t duration) {
		if (!active) since = now;
		active = inside;
		return inside && now - since >= duration;
	}
};
}  // namespace

MotionResult Motions::follow(const Trajectory& plan, int timeout, bool settling, bool scale,
                             double gain, double damping, bool ltv, SettleParams params) {
	if (plan.empty()) return finish({MotionStatus::IMPOSSIBLE});
	const bool ramsete = !ltv || std::isfinite(gain) || std::isfinite(damping) || std::isfinite(b) ||
	                     std::isfinite(bBar) || std::isfinite(zeta);
	const bool passing = std::fabs(plan.back().v) > 1e-6;
	const bool tracking = plan.size() > 1;
	const double step = tracking ? plan[1].t - plan[0].t : 0.01;  // between its states
	lemlib::Drivetrain& d = Access::wheels(chassis);
	const Limits l = limits();
	const double half = d.trackWidth / 2;
	const double kP = drive.kP > 0 ? drive.kP : 4 * l.kV;
	// Whether a limit of the tracker's own held a side back on this tick (vexsim counts it)
	[[maybe_unused]] bool clipped = false;
	// The wheels' speeds are two ticks old by the time the volts they ask for act. So they're
	// compared with what the wheels were told two ticks ago: with what they're told now, they'd
	// be behind whenever the plan speeds up, and get volts for it that it has already.
	const std::size_t old = ramsete ? 0 : 2;
	std::deque<double> told[2];
	// A side's volts: the model, for its wheels at v (in/s) speeding up at a (in/s^2) while the
	// robot turns at w (rad/s, `side` -1 left, 1 right), and how far its wheels are behind
	auto volts = [&](double v, double a, double w, double side, double now) {
		double sign = v > 1e-3 ? 1.0 : v < -1e-3 ? -1.0 : 0.0;
		std::deque<double>& then = told[side > 0];
		if (then.empty()) then.assign(old, std::isfinite(now) ? now : 0.0);
		then.push_back(v);
		double behind = std::isfinite(now) ? then.front() - now : 0.0;
		then.pop_front();
		double request = drive.kS * sign + l.kV * v + drive.kA * a + side * drive.kT * std::tanh(w / TURNING) + kP * behind;
		// Limit the voltage across the winding relative to estimated back EMF: it
		// drives the motor's current, which its firmware limits (2.5 A, at about
		// 6.8 V). The plan keeps to Limits::maxDrop, and the rest is for corrections.
		if (!std::isfinite(now)) return request;
		const double dropLimit = std::max(6.5, drive.kS + drive.kT + 1.5);
		const double emf = l.kV * now;
		const double held = std::clamp(request, emf - dropLimit, emf + dropLimit);
		if (held != request) clipped = true;
		return held;
	};
	const double width = d.trackWidth * M_PER_IN;
	auto given = [](double motion, double all, double usual) {
		return std::isfinite(motion) ? motion : std::isfinite(all) ? all : usual;
	};
	const double beta = std::isfinite(b) ? b : given(gain, bBar, 2.0) / (width * width);
	const double damp = given(damping, zeta, 0.7);
	// Feed forward one control cycle of wheel speed. Keep the position error
	// referenced to the current point in the plan.
	constexpr double SPEED_LEAD = 0.010, YAW_HORIZON = 0.040;
	// In a bend, omni wheels slide until those at the front hold: the robot turns about a point that
	// far ahead of the one its odometry follows, which goes sideways, outwards. How far ahead is its
	// sideways speed over its turning, which its odometry has: measured in hard bends (in gentle
	// ones it hardly slides), and kept for the motions after this one. Until then it's taken for a
	// robot that doesn't slide, as on grippy wheels. LTV gets ready for a slide (ltvGains). RAMSETE
	// faces the way the path goes a moment later, by as much. Odometry that can't see a slide
	// measures none, which is right for it: by its account the robot goes where it points.
	constexpr double MOST_PIVOT = 6, MOST_SLIDE = 0.12, LEARNING = 0.25;  // in, s, s
	// It turns about a point of its own, which may not be the one its odometry follows: with its
	// weight or its grip at one end it's nearer that end. How far ahead of it the other is shows when
	// it turns on the spot, in how fast that one goes sideways for its turning. Until that's steady
	// the robot still slides from a push or a bend. Kept for the next motions too.
	constexpr double STEADY = 20, MEMORY = 0.3, MOST_AHEAD = 8;  // in/s^2, s, in (further off: a push)
	// Turning on the spot, omni wheels at the corners don't stop a slide: those in front push one
	// way and those behind the other. With none in the middle the robot slid on for inches, and
	// took that for a point off its middle that it turns about. So it comes to rest before such a
	// turn, for no longer than this: one that's pushed all the while turns as it can.
	constexpr double AT_REST = 3, ON_THE_SPOT = 1.5;  // in/s, rad/s
	constexpr std::uint32_t REST_MS = 400;
	bool pivoting = false;       // it turns on the spot
	std::uint32_t resting = 0;  // ms, before it does
	double slide, pivot, ahead;                 // s, in, in
	{
		std::lock_guard<pros::Mutex> lock(history->mutex);
		history->count++;
		slide = history->slide;
		pivot = history->pivot;
		ahead = history->ahead;
	}
	const double hardest = 0.7 * l.maxLateralAccel;  // in/s^2, from which a bend is a hard one
	double worked = pivot;                           // out with this one
	auto table = ramsete ? std::vector<Gain>{} : ltvGains(plan, worked, hardest);
	double turned = 10, swung = ahead * turned;  // rad^2/s^2, in rad/s^2: what it was counts a little
	// Drift that the bend doesn't account for is a push, met before it has moved the robot far
	constexpr double PUSH_HORIZON = 0.40, UNSURE = 8;  // s, in/s
	double forward = 0, lateral = 0, spin = 0;  // in/s, in/s, rad/s, in the robot's frame
	double lateralRate = 0, spinRate = 0;       // in/s^2, rad/s^2: how fast they change
	const State& goal = plan.back();
	const double facing = standard(params.heading);  // the way it has to face at the end, or NaN
	const bool faces = std::isfinite(facing);
	bool aiming = false, reverse = false;  // on its way to a point beside it, and in which gear
	constexpr std::uint32_t AIM_MS = 1500, TRIES = 4;
	std::uint32_t tries = 0, aimBy = 0;    // how often it has set off to one, and when it gives this one up
	MotionResult result;
	Window small, large, blocked;
	Travel speed;
	const std::uint32_t start = pros::millis();
	std::uint32_t previous = start, restBy = 0;
	bool atEnd = false, stalled = false;
	double t = 0, rate = 1, demand = 0;
	lemlib::Pose last = chassis.getPose(true, true);
	float& travelled = Access::travelled(chassis);
	travelled = 0;
	for (;;) {
		const std::uint32_t ms = pros::millis() - start;
		const auto pose = chassis.getPose(true, true);
		const double delta = pose.distance(last);
		// How it moves, in its own frame. A short low-pass filter smooths the
		// odometry updates.
		const double dt = (ms - result.durationMs) * 0.001;
		if (dt > 0) {
			const double dh = std::remainder(pose.theta - last.theta, 2 * PI);
			const double mid = last.theta + dh / 2, dx = pose.x - last.x, dy = pose.y - last.y;
			const double weight = 1 - std::exp(-dt / 0.030);
			forward += weight * ((dx * std::cos(mid) + dy * std::sin(mid)) / dt - forward);
			const double lateralWas = lateral, spinWas = spin;
			lateral += weight * ((dy * std::cos(mid) - dx * std::sin(mid)) / dt - lateral);
			spin += weight * (dh / dt - spin);
			lateralRate += weight * ((lateral - lateralWas) / dt - lateralRate);
			spinRate += weight * ((spin - spinWas) / dt - spinRate);
			if (std::fabs(spin) > 1 && std::fabs(forward) < 4 &&
			    std::fabs(lateralRate - lateral / spin * spinRate) < STEADY && std::fabs(lateral / spin) < MOST_AHEAD) {
				const double keep = std::exp(-dt / MEMORY);
				swung = keep * swung + lateral * spin;
				turned = keep * turned + spin * spin;
				ahead = swung / turned;
			}
			const double bend = forward * spin;  // (a slide is out of it: a drift inwards is a push)
			if (tracking && std::fabs(bend) > hardest && bend * lateral <= 0) {
				const double learned = 1 - std::exp(-dt / LEARNING), point = std::fabs(lateral / spin);
				slide += learned * (std::min(-lateral / bend, MOST_SLIDE) - slide);
				if (point < 8) pivot += learned * (std::min(point, MOST_PIVOT) - pivot);  // (further off: a push)
			}
		}
		last = pose;
		travelled += delta;
		t += dt * rate;
		result.durationMs = ms;
		result.exitSpeedInS = speed.update(ms, delta);
		const double gx = goal.x - pose.x, gy = goal.y - pose.y;
		result.errorIn = std::hypot(gx, gy);
		if (!Access::running(chassis)) {
			result.status = MotionStatus::CANCELLED;
			break;
		}
		// A disturbance can carry a stopped reference far from its target.
		// Recover position under the motion deadline before starting the
		// 750 ms stop test. Standalone settle always uses its own deadline.
		const bool spent = tries >= TRIES && !aiming;  // it stops where it is, facing the way it has to
		if (scale && !spent && result.errorIn > params.largeTolerance) atEnd = false;
		const bool slow = ms >= 30 && result.exitSpeedInS < params.stopSpeed;
		stalled = blocked.held(slow && std::fabs(demand) > 10, ms, 150);
		if (ms >= static_cast<std::uint32_t>(std::max(0, timeout)) || (atEnd && ms >= restBy)) {
			result.status = stalled ? MotionStatus::STALLED : MotionStatus::TIMEOUT;
			break;
		}
		double v = 0, w = 0, a = 0, alpha = 0;
		if (t >= goal.t) {
			if (passing || !settling) {
				result.status = MotionStatus::PASSED;
				break;
			}
			const bool close = result.errorIn <= params.tolerance;
			const double turn = faces ? std::remainder(facing - pose.theta, 2 * PI) : 0;
			const bool faced = std::fabs(turn) <= radians(params.headingTolerance);
			constexpr double yawLimit = 3.5;  // rad/s: quicker, grippy wheels at one end lose their hold
			const auto turnMs = static_cast<std::uint32_t>(std::fabs(turn) / yawLimit * 1000);
			if (!atEnd && (!scale || close || spent)) {
				atEnd = true;
				restBy = ms + params.timeoutMs + turnMs;
			}
			// A sideways correction can rotate in place for longer than the
			// large window, and the last of a turn back outlast the small one.
			// Don't count the turn itself as a stop.
			const bool quiet = std::fabs(spin) < radians(10);
			const bool precise = small.held(slow && quiet && close && faced, ms, params.smallMs);
			const bool near = large.held(slow && quiet && faced && result.errorIn < params.largeTolerance,
			                             ms, params.largeMs);
			// Allow for a small difference between the filtered tracking
			// wheel estimate and chassis speed on the last tick.
			if ((precise || near) && (!tracking || result.exitSpeedInS < .9 * params.stopSpeed)) {
				result.status = MotionStatus::SETTLED;
				break;
			}
			// From here on it's the point it turns about that has a way to go (tx, ty): in line with
			// the target or, if it has a way to face, to where that turn leaves the other point on it.
			const double c = std::cos(pose.theta), s = std::sin(pose.theta);
			const double tx = gx + ahead * (c - (faces ? std::cos(facing) : 0));
			const double ty = gy + ahead * (s - (faces ? std::sin(facing) : 0));
			const double away = faces ? std::hypot(tx, ty) : result.errorIn;
			const bool there = away <= params.tolerance;
			// Is that beside the line it has to end along? Then it has to turn, go there and
			// turn back: worth it for a miss that's clear of the tolerance. (With no way to face,
			// any miss is one.)
			const double beside = faces ? std::fabs(ty * std::cos(facing) - tx * std::sin(facing)) : away;
			const double bearing0 = std::remainder(std::atan2(ty, tx) - pose.theta, 2 * PI);
			// How far it would turn in all to go there in a gear, and then face the way it has to
			auto turning = [&](bool back) {
				const double first = std::remainder(bearing0 + (back ? PI : 0), 2 * PI);
				return std::fabs(first) + (faces ? std::fabs(std::remainder(turn - first, 2 * PI)) : 0);
			};
			if (!aiming && !spent && beside > (faces ? 1.5 : 1) * params.tolerance) {
				aiming = true;
				tries++;
				reverse = turning(true) < turning(false);
				aimBy = ms + AIM_MS + static_cast<std::uint32_t>(away / 24 * 1000);
			} else if (aiming && (ms >= aimBy || (faces ? away < 0.6 * params.tolerance || (there && slow) : there))) {
				aiming = false;  // there, or it won't get there: it has yet to turn back
				restBy = ms + params.timeoutMs + turnMs;
			}
			const double along = tx * c + ty * s - (faces ? 0 : ahead);
			if (aiming) {
				// Face the point in the gear that turns it least. At large angles remove the
				// sideways error by turning first, never by projecting it away.
				if (turning(!reverse) + 0.35 < turning(reverse)) reverse = !reverse;
				double bearing = std::remainder(bearing0 + (reverse ? PI : 0), 2 * PI);
				// (With no way to face it's enough to pass near. A target close to the point it turns
				// about is one way and then the other from there)
				if (!faces && std::fabs(ty * c - tx * s) < 0.5 * params.tolerance) bearing = 0;
				if (!there) w = std::clamp(9 * bearing - 0.2 * spin, -yawLimit, yawLimit);
				// Taper smoothly to zero at 30 degrees. A full-speed step at that
				// boundary can carry the chassis across the target before it turns.
				if (there) v = 9 * along;
				else if (std::fabs(bearing) <= PI / 6) v = std::clamp(9 * along, -24.0, 24.0) * std::cos(3 * bearing);
			} else if (faces) {
				// Turn the way it has to face, and take up what's left along that line
				// (inside tolerance too, while it comes to rest).
				if (std::fabs(turn) > radians(params.headingTolerance) / 2)
					w = std::clamp(12 * turn - 0.2 * spin, -yawLimit, yawLimit);
				if (std::fabs(turn) <= PI / 6 && away > 0.3 * params.tolerance)
					v = std::clamp(9 * along, -24.0, 24.0) * std::cos(3 * turn);
			}
			// Driven while it turns harder than its wheels hold it, it would swing round the point.
			// (They hold twice what a plan asks of them in a bend.)
			const double held = 2 * l.maxLateralAccel / std::max(std::fabs(spin), 0.1);
			v = std::clamp(v, -held, held);
			if (std::fabs(w) < ON_THE_SPOT || std::fabs(v) > 1) {
				pivoting = false;
				resting = 0;
			} else if (!pivoting) {
				pivoting = std::hypot(forward, lateral) < AT_REST || resting >= REST_MS;
				if (!pivoting) {
					w = 0;
					const auto tick = static_cast<std::uint32_t>(std::lround(dt * 1000));
					for (std::uint32_t* time : {&resting, &aimBy, &restBy}) *time += tick;
				}
			}
		} else {
			const State want = sample(plan, t);
#ifdef VEXSIM
			// Reference at this real tick, including any slowdown or pause.
			vexsim::report_plan((planOffsetMs + ms) * 0.001, want.x, want.y);
#endif
			const double dx = want.x - pose.x, dy = want.y - pose.y;
			const double lag = (dx * std::cos(want.heading) + dy * std::sin(want.heading)) *
			                   (want.v < 0 ? -1 : 1);
			result.maxLagIn = std::max(result.maxLagIn, lag);
			rate = !scale ? 1 : stalled ? 0 : std::clamp(1 - (lag - l.maxLead) / 4, 0.0, 1.0);
			// Slow the reference clock, keeping drive authority to catch up even at zero rate.
			const double c = std::cos(pose.theta), s = std::sin(pose.theta);
			const State led = ramsete ? sample(plan, t + std::min(slide, 0.5 * t)) : want;  // (at rest it doesn't slide yet)
			const double ex = (c * dx + s * dy) * M_PER_IN, ey = (-s * dx + c * dy) * M_PER_IN;
			const double eh = std::remainder(led.heading - pose.theta, 2 * PI);
			const double vd = sample(plan, t + SPEED_LEAD).v * M_PER_IN, wd = want.omega;
			double push = lateral + spin * (ramsete ? slide * forward : std::copysign(pivot, forward));
			const double drift = std::max(0.0, std::fabs(push) - UNSURE);
			const bool inwards = lateral * want.v * want.omega > 0;  // no bend slides it that way
			push = std::copysign(std::max(0.0, std::fabs(push) - (inwards ? 0 : UNSURE)), push);
			const double lateralError = ey - push * M_PER_IN * PUSH_HORIZON;
			const double headingError = eh - (spin - wd) * YAW_HORIZON;
			if (ramsete) {
				const double k = 2 * damp * std::sqrt(wd * wd + beta * vd * vd);
				const double sinc = std::fabs(eh) > 1e-6 ? std::sin(eh) / eh : 1.0;
				v = (vd * std::cos(eh) + k * ex) / M_PER_IN;
				w = led.omega + k * headingError + beta * vd * sinc * lateralError;
			} else {
				if (std::fabs(pivot - worked) > 0.5) table = ltvGains(plan, worked = pivot, hardest);
				Gain u = table[std::min(table.size() - 2, static_cast<std::size_t>(t / step))];
				// The regulator is worked out for small errors, and for as long as the plan has left. (Near
				// its end it turns away from an error, which swings the robot's middle the right way.)
				// Further off than any plan it keeps to, the robot has longer, for the plan waits.
				const double off = std::max({std::fabs(ey) / 0.04, std::fabs(ex) / 0.10, std::fabs(eh) / 0.5});
				const double far = std::clamp(off - 1, 0.0, 1.0);  // (m, m, rad)
				const Gain line = straightGain(std::copysign(std::max(10.0, std::fabs(want.v)), want.v));
				for (double Gain::*g : {&Gain::vx, &Gain::vy, &Gain::vh, &Gain::wx, &Gain::wy, &Gain::wh, &Gain::v, &Gain::w})
					u.*g += far * (line.*g - u.*g);
				// And it would turn right round, or stop where its terms cancel: it comes back to the
				// path at most so steeply, and the rest is held to what the regulator is good for.
				constexpr double STEEPEST = 1.2, FAR = 0.3;  // rad, m
				const double most = std::max(1e-6, STEEPEST * std::fabs(u.wh));
				// For a slide to come it would back up first where a bend is near and tight, by inches
				u.v = std::clamp(u.v, -0.5 * std::fabs(vd), 0.5 * std::fabs(vd));
				// Where the plan all but waits for it, it doesn't turn on with the plan either: that and
				// its way back can cancel out, and it stood there
				const double turning = std::min(1.0, 2 * rate) * (want.omega + u.w);
				v = (vd * std::cos(eh) + u.v + u.vx * ex + u.vy * std::clamp(lateralError, -FAR, FAR) +
				     u.vh * std::clamp(headingError, -1.0, 1.0)) / M_PER_IN;
				w = turning + u.wx * std::clamp(ex, -FAR, FAR) + u.wh * headingError +
				    most * std::tanh(u.wy * lateralError / most);
			}
			a = want.a;
			alpha = want.alpha;
			// Limit the lateral acceleration of a catch-up manoeuvre. Asking for
			// speed and yaw together during a shove otherwise grows the slide. And
			// thrown sideways, the robot needs its wheels' grip to stop that first:
			// turning on at speed with the plan, it slides for seconds.
			double lateralLimit = std::max(50.0, std::fabs(want.v * want.omega));
			if (!ramsete) lateralLimit = std::max(l.maxLateralAccel / 4, lateralLimit - drift / 0.2);  // s
			if (std::fabs(v * w) > lateralLimit) v = std::copysign(lateralLimit / std::fabs(w), v);
		}
		demand = v;
		clipped = false;
		double left = volts(v - w * half, a - alpha * half, w, -1, wheel_speed(*d.leftMotors, d));
		double right = volts(v + w * half, a + alpha * half, w, 1, wheel_speed(*d.rightMotors, d));
		const double biggest = std::max(std::fabs(left), std::fabs(right));
		constexpr double outputLimit = 11.5;
		if (biggest > outputLimit) {
			left *= outputLimit / biggest;
			right *= outputLimit / biggest;
			clipped = true;
		}
#ifdef VEXSIM
		if (clipped) vexsim::report_saturated();
#endif
		d.leftMotors->move_voltage(static_cast<std::int32_t>(std::lround(left * 1000)));
		d.rightMotors->move_voltage(static_cast<std::int32_t>(std::lround(right * 1000)));
		pros::Task::delay_until(&previous, 10);
	}
	{
		std::lock_guard<pros::Mutex> lock(history->mutex);
		history->slide = slide;
		history->pivot = pivot;
		history->ahead = ahead;
	}
	return finish(result, passing);
}

}  // namespace vexsim
