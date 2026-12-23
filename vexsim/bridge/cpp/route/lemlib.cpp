// The route runner's part for LemLib 0.5 (after common.cpp): each step made as an export
// makes it, LemLib's own motions and vexsim's (vexsim/motions.hpp), in place of the routine
// autonomous() calls.

#include "vexsim/motions.hpp"

namespace vexsim_route {

lemlib::Chassis& chassis();  // the project's own, defined after this

// LemLib keeps the mutex its motions queue on private, as the shim's pros::Mutex keeps its
// handle; an explicit instantiation may name them.
pros::Mutex& motion_mutex(lemlib::Chassis& c);
pros::mutex_t handle_of(pros::Mutex& m);

template <pros::Mutex lemlib::Chassis::*Member>
struct MotionMutex {
	friend pros::Mutex& motion_mutex(lemlib::Chassis& c) { return c.*Member; }
};
template struct MotionMutex<&lemlib::Chassis::mutex>;

template <std::atomic<pros::mutex_t> pros::Mutex::*Member>
struct MutexHandle {
	friend pros::mutex_t handle_of(pros::Mutex& m) { return (m.*Member).load(); }
};
template struct MutexHandle<&pros::Mutex::mutex>;

template <typename T>
void set(const Step& s, const char* key, T& field) {
	const std::string* value = s.option(key);
	if (!value) return;
	if constexpr (std::is_same_v<T, bool>) {
		field = *value == "true";
	} else if constexpr (std::is_same_v<T, lemlib::AngularDirection>) {
		field = *value == "cw"    ? lemlib::AngularDirection::CW_CLOCKWISE
		        : *value == "ccw" ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE
		                          : lemlib::AngularDirection::AUTO;
	} else {
		field = static_cast<T>(std::strtod(value->c_str(), nullptr));
	}
}

template <typename Params>
void speeds(const Step& s, Params& p) {
	set(s, "max_speed", p.maxSpeed);
	set(s, "min_speed", p.minSpeed);
	set(s, "early_exit", p.earlyExitRange);
}

lemlib::DriveSide side(const std::string& word) {
	return word == "right" ? lemlib::DriveSide::RIGHT : lemlib::DriveSide::LEFT;
}

template <typename Params>
const char* tracking(const Step& s, Params& p, vexsim::Motions& motions) {
	set(s, "forwards", p.forwards);
	set(s, "max_velocity", p.maxVelocity);
	set(s, "max_accel", p.maxAccel);
#ifdef VEXSIM_HAS_PROFILE_OPTIONS
	set(s, "max_lateral_accel", p.maxLateralAccel);
	set(s, "max_volts", p.maxVolts);
	set(s, "start_velocity", p.startVelocity);
	set(s, "end_velocity", p.endVelocity);
	set(s, "c2", p.c2);
	set(s, "ltv", p.ltv);
#else
	if (s.option("max_lateral_accel") || s.option("max_volts") || s.option("start_velocity") ||
	    s.option("end_velocity") || s.option("c2") || s.option("ltv"))
		return "update the project's vexsim motions library to use these profile options";
#endif
#ifdef VEXSIM_HAS_MOTION_RESULTS
	set(s, "b_bar", p.bBar);
	set(s, "zeta", p.zeta);
	set(s, "settle", p.settle);
	set(s, "time_scaling", p.timeScaling);
	// An async call copies this callback. Keep the original step number even if another
	// motion has since been queued, or its caller has already returned.
	motions.onEnd = [number = s.number](const vexsim::MotionResult& result) {
		note("step %d motion ends %s %.6f %.6f %u %.6f", number, result.name(), result.errorIn,
		     result.exitSpeedInS, static_cast<unsigned>(result.durationMs), result.maxLagIn);
	};
#else
	// An export never overwrites a project's own library. Existing routes still use
	// its original behaviour, but don't silently ignore options that it can't honour.
	if (s.option("b_bar") || s.option("zeta") || s.option("settle") || s.option("time_scaling"))
		return "update the project's vexsim motions library to use these tracking options";
#endif
	return nullptr;
}

// One step, made as an export makes it: nullptr once done, else why it couldn't be
const char* run_step(const Step& s, lemlib::Chassis& c, vexsim::Motions& motions) {
	const std::string* async = s.option("async");
	bool go_on = async ? *async == "true" : true;  // LemLib's default
	if (s.kind == "wait") {
		pros::delay(static_cast<std::uint32_t>(s.whole_at(0)));
	} else if (s.kind == "wait_until") {
		c.waitUntil(static_cast<float>(s.number_at(0)));
	} else if (s.kind == "wait_until_done") {
		c.waitUntilDone();
	} else if (s.kind == "call") {
		if (s.words.empty()) return "no function named";
		return call(s.words[0], Args(s.words, 1));
	} else if (s.kind == "move_to_point") {
		lemlib::MoveToPointParams p;
		set(s, "forwards", p.forwards);
		speeds(s, p);
		c.moveToPoint(s.number_at(0), s.number_at(1), s.whole_at(2), p, go_on);
	} else if (s.kind == "move_to_pose") {
		lemlib::MoveToPoseParams p;
		set(s, "forwards", p.forwards);
		set(s, "horizontal_drift", p.horizontalDrift);
		set(s, "lead", p.lead);
		speeds(s, p);
		c.moveToPose(s.number_at(0), s.number_at(1), s.number_at(2), s.whole_at(3), p, go_on);
	} else if (s.kind == "turn_to_heading") {
		lemlib::TurnToHeadingParams p;
		set(s, "direction", p.direction);
		speeds(s, p);
		c.turnToHeading(s.number_at(0), s.whole_at(1), p, go_on);
	} else if (s.kind == "turn_to_point") {
		lemlib::TurnToPointParams p;
		set(s, "forwards", p.forwards);
		set(s, "direction", p.direction);
		speeds(s, p);
		c.turnToPoint(s.number_at(0), s.number_at(1), s.whole_at(2), p, go_on);
	} else if (s.kind == "swing_to_heading") {
		lemlib::SwingToHeadingParams p;
		set(s, "direction", p.direction);
		speeds(s, p);
		c.swingToHeading(s.number_at(0), side(s.words.size() > 1 ? s.words[1] : ""), s.whole_at(2), p, go_on);
	} else if (s.kind == "swing_to_point") {
		lemlib::SwingToPointParams p;
		set(s, "forwards", p.forwards);
		set(s, "direction", p.direction);
		speeds(s, p);
		c.swingToPoint(s.number_at(0), s.number_at(1), side(s.words.size() > 2 ? s.words[2] : ""), s.whole_at(3),
		               p, go_on);
	} else if (s.kind == "move_arc") {
		vexsim::ArcParams p;
		if (const char* why = tracking(s, p, motions)) return why;
		motions.moveArc(s.number_at(0), s.number_at(1), s.whole_at(2), p, go_on);
	} else if (s.kind == "ramsete") {
		vexsim::PathParams p;
		if (const char* why = tracking(s, p, motions)) return why;
		set(s, "end_heading", p.endHeading);
		if (s.words.size() < 3) return "no points to go through";
		std::vector<vexsim::Waypoint> points;
		for (std::size_t k = 0; k + 2 < s.words.size(); k += 2) points.push_back({s.number_at(k), s.number_at(k + 1)});
		motions.ramsete(points, s.whole_at(s.words.size() - 1), p, go_on);
	} else {
		return "this runner doesn't know that kind of step";
	}
	return nullptr;
}

void motion_started(std::uint32_t k) { note("motion %u starts", static_cast<unsigned>(k)); }

void motion_ended(std::uint32_t k) {
	lemlib::Pose p = chassis().getPose();
	note("motion %u ends %.4f %.4f %.4f", static_cast<unsigned>(k), p.x, p.y, p.theta);
}

void run() {
	Route route;
	std::string why;
	if (!read(std::getenv("VEXSIM_ROUTE"), route, why)) {
		note("can't run: %s", why.c_str());
		return;
	}
	vexsim::Drive drive;
	if (!route.drive.empty()) {
		float* fields[] = {&drive.kS, &drive.kV,          &drive.kA,       &drive.kT,
		                   &drive.kP, &drive.maxVelocity, &drive.maxAccel, &drive.maxLateralAccel};
		for (int k = 0; k < 8; k++) *fields[k] = std::strtof(route.drive[k].c_str(), nullptr);
	}
	lemlib::Chassis& c = chassis();
	vexsim::Motions motions(c, drive);
	vexsim_follow_tasks(handle_of(motion_mutex(c)), motion_started, motion_ended);
	c.setPose(route.start[0], route.start[1], route.start[2]);
	note("starts");
	for (const Step& s : route.steps) {
		note("step %d starts %u", s.number, static_cast<unsigned>(vexsim_followed_count()));
		if (const char* failed = run_step(s, c, motions)) {
			note("can't run: step %d (%s): %s", s.number, s.kind.c_str(), failed);
			return;
		}
		lemlib::Pose p = c.getPose();
		note("step %d called %u %.4f %.4f %.4f", s.number, static_cast<unsigned>(vexsim_followed_count()), p.x,
		     p.y, p.theta);
	}
	note("ends");
}

struct Register {
	Register() {
		const char* path = std::getenv("VEXSIM_ROUTE");
		if (path && *path) vexsim_set_route(run);
	}
} register_route;

}  // namespace vexsim_route
