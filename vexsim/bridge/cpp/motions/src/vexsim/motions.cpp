// vexsim's motions for a LemLib 0.5 chassis (vexsim/motions.hpp).
#include "vexsim/motions.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>

#include "pros/rtos.hpp"
#ifdef VEXSIM
#include "vexsim/sim.hpp"
#endif

namespace vexsim {
namespace {

constexpr double PI = 3.14159265358979323846;
constexpr double M_PER_IN = 0.0254;  // RAMSETE's gains are in SI units
constexpr double TURNING = 0.15;     // rad/s: turning faster than this, the scrub is all there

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
		default: return "RUNNING";
	}
}

MotionResult Motions::last() const {
	std::lock_guard<pros::Mutex> lock(history->mutex);
	return history->result;
}

MotionResult Motions::finish(MotionResult result, bool passing) {
	const auto& d = Access::wheels(chassis);
	if (!passing || result.status != MotionStatus::PASSED) {
		d.leftMotors->brake();
		d.rightMotors->brake();
	}
	{
		std::lock_guard<pros::Mutex> lock(history->mutex);
		history->result = result;
	}
	if (onEnd) onEnd(result);
	Access::travelled(chassis) = -1;
	Access::release(chassis);
	return result;
}

MotionResult Motions::settle(double x, double y, SettleParams params) {
	Access::request(chassis);
	if (!Access::running(chassis)) return finish({MotionStatus::CANCELLED});
	State goal;
	goal.x = x;
	goal.y = y;
	return follow({goal}, params.timeoutMs, true, false, bBar, zeta, params);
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
	return follow(planArc(p.x, p.y, p.theta, std::fabs(radius), -radians(degrees), params.forwards, speed, l),
	              timeout, params.settle, params.timeScaling, params.bBar, params.zeta, {}, params.ltv);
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
	return follow(planPath(p.x, p.y, p.theta, points, params.forwards, end, speed, l),
	              timeout, params.settle, params.timeScaling, params.bBar, params.zeta, {}, params.ltv);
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
                             double gain, double damping, SettleParams params, bool ltv) {
	if (plan.empty()) return finish({MotionStatus::CANCELLED});
	const auto table = ltv ? ltvGains(plan) : std::vector<Gain>{};
	const bool passing = std::fabs(plan.back().v) > 1e-6;
	const bool tracking = plan.size() > 1;
	lemlib::Drivetrain& d = Access::wheels(chassis);
	const double half = d.trackWidth / 2;
	const double kV = drive.kV > 0 ? drive.kV : 12 / top_speed(d);
	const double kP = drive.kP > 0 ? drive.kP : 4 * kV;
	// Whether a limit of the tracker's own held a side back on this tick (vexsim counts it)
	[[maybe_unused]] bool clipped = false;
	// A side's volts: the model, for its wheels at v (in/s) speeding up at a (in/s^2) while the
	// robot turns at w (rad/s, `side` -1 left, 1 right), and how far its wheels are behind
	auto volts = [&](double v, double a, double w, double side, double now) {
		double sign = v > 1e-3 ? 1.0 : v < -1e-3 ? -1.0 : 0.0;
		double behind = std::isfinite(now) ? v - now : 0.0;
		double request = drive.kS * sign + kV * v + drive.kA * a + side * drive.kT * std::tanh(w / TURNING) + kP * behind;
		// Reserve current for speed transients between encoder updates. Limit
		// the voltage across the winding relative to estimated back EMF.
		if (!std::isfinite(now)) return request;
		const double emf = kV * now;
		const double held = std::clamp(request, emf - 5.0, emf + 5.0);
		if (held != request) clipped = true;
		return held;
	};
	const double width = d.trackWidth * M_PER_IN;
	const double beta = std::isfinite(b) ? b : (std::isfinite(gain) ? gain : bBar) / (width * width);
	const double damp = std::isfinite(damping) ? damping : zeta;
	const double lead = limits().maxLead;
	// Feed forward one control cycle of wheel speed and eight of turn rate.
	// The chassis starts rotating later than the wheels start moving. Keep the
	// position and heading errors referenced to the current point in the plan.
	constexpr double SPEED_LEAD = 0.010, TURN_LEAD = 0.080;
	constexpr double SLIP_HORIZON = 0.40, YAW_HORIZON = 0.040;
	double lateral = 0, spin = 0;
	const State& goal = plan.back();
	MotionResult result;
	Window small, large, blocked;
	Travel speed;
	const std::uint32_t start = pros::millis();
	std::uint32_t previous = start, settlingAt = 0;
	bool atEnd = false, stalled = false;
	double t = 0, rate = 1, demand = 0;
	lemlib::Pose last = chassis.getPose(true, true);
	float& travelled = Access::travelled(chassis);
	travelled = 0;
	for (;;) {
		const std::uint32_t ms = pros::millis() - start;
		const auto pose = chassis.getPose(true, true);
		const double delta = pose.distance(last);
		// Estimate lateral slip in the robot frame, independently of its yaw.
		// A short low-pass filter smooths the odometry updates.
		const double dt = (ms - result.durationMs) * 0.001;
		if (dt > 0) {
			const double dh = std::remainder(pose.theta - last.theta, 2 * PI);
			const double mid = last.theta + dh / 2;
			const double sideways = (pose.y - last.y) * std::cos(mid) - (pose.x - last.x) * std::sin(mid);
			const double weight = 1 - std::exp(-dt / 0.030);
			lateral += weight * (sideways / dt - lateral);
			spin += weight * (dh / dt - spin);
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
		if (scale && result.errorIn > params.largeTolerance) atEnd = false;
		const bool slow = ms >= 30 && result.exitSpeedInS < params.stopSpeed;
		stalled = blocked.held(slow && std::fabs(demand) > 10, ms, 150);
		if (ms >= static_cast<std::uint32_t>(std::max(0, timeout)) ||
		    (atEnd && ms - settlingAt >= params.timeoutMs)) {
			result.status = stalled ? MotionStatus::STALLED : MotionStatus::TIMEOUT;
			break;
		}
		double v = 0, w = 0, a = 0, alpha = 0;
		if (t >= goal.t) {
			if (passing || !settling) {
				result.status = MotionStatus::PASSED;
				break;
			}
			if (!atEnd && (!scale || result.errorIn <= params.tolerance)) {
				atEnd = true;
				settlingAt = ms;
			}
			const bool close = result.errorIn <= params.tolerance;
			// A sideways correction can rotate in place for longer than the
			// large window. Don't count the turn itself as a stop.
			const bool quiet = std::fabs(spin) < radians(10);
			const bool precise = small.held(slow && close, ms, params.smallMs);
			const bool near = large.held(slow && quiet && result.errorIn < params.largeTolerance,
			                             ms, params.largeMs);
			// Allow for a small difference between the filtered tracking
			// wheel estimate and chassis speed on the last tick.
			if (quiet && (precise || near) && (!tracking || result.exitSpeedInS < .9 * params.stopSpeed)) {
				result.status = MotionStatus::SETTLED;
				break;
			}
			if (!close || (tracking && result.errorIn > params.tolerance * 0.3)) {
				// Face the point in the nearer gear. At large angles remove the
				// sideways error by turning first, never by projecting it away.
				double bearing = std::remainder(std::atan2(gy, gx) - pose.theta, 2 * PI);
				const bool reverse = std::fabs(bearing) > PI / 2;
				if (reverse) bearing -= std::copysign(PI, bearing);
				// Inside tolerance, trim remaining along-track error without
				// turning in place for a fraction of an inch.
				const double yawLimit = tracking ? 3.5 : 5.0;
				if (!close) w = std::clamp(9 * bearing - 0.2 * spin, -yawLimit, yawLimit);
				// Taper smoothly to zero at 30 degrees. A full-speed step at that
				// boundary can carry the chassis across the target before it turns.
				if (close) v = 9 * (gx * std::cos(pose.theta) + gy * std::sin(pose.theta));
				else if (std::fabs(bearing) <= PI / 6)
					v = (reverse ? -1 : 1) * std::min(24.0, 9 * result.errorIn) * std::cos(3 * bearing);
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
			rate = !scale ? 1 : stalled ? 0 : std::clamp(1 - (lag - lead) / 4, 0.0, 1.0);
			// Slow the reference clock, keeping drive authority to catch up even at zero rate.
			const double c = std::cos(pose.theta), s = std::sin(pose.theta);
			const double ex = (c * dx + s * dy) * M_PER_IN, ey = (-s * dx + c * dy) * M_PER_IN;
			const double eh = std::remainder(want.heading - pose.theta, 2 * PI);
			const double vd = sample(plan, t + SPEED_LEAD).v * M_PER_IN, wd = want.omega;
			const double lateralError = ey - lateral * M_PER_IN * SLIP_HORIZON;
			const double headingError = eh - (spin - wd) * YAW_HORIZON;
			const double yaw = sample(plan, t + TURN_LEAD).omega;
			if (ltv && tracking) {
				const auto& u = table[std::min(table.size() - 2, static_cast<std::size_t>(t * 100))];
				v = (vd * std::cos(eh) + u.vx * ex + u.vy * lateralError + u.vh * headingError) / M_PER_IN;
				w = yaw + u.wx * ex + u.wy * lateralError + u.wh * headingError;
			} else {
				const double k = 2 * damp * std::sqrt(wd * wd + beta * vd * vd);
				const double sinc = std::fabs(eh) > 1e-6 ? std::sin(eh) / eh : 1.0;
				v = (vd * std::cos(eh) + k * ex) / M_PER_IN;
				w = yaw + k * headingError + beta * vd * sinc * lateralError;
			}
			a = want.a;
			alpha = want.alpha;
			// Limit the lateral acceleration of a catch-up manoeuvre. Asking for
			// speed and yaw together during a shove otherwise grows the slide.
			const double lateralLimit = std::max(50.0, std::fabs(want.v * want.omega));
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
	return finish(result, passing);
}

}  // namespace vexsim
