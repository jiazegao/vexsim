// The route runner's part for FBLib (after common.cpp): each step made as an export makes
// it, where the robot's code runs its routine (FBLib's AutonSelector::runSelected() asks for
// the run's route, or the program's own simulator::runRoute()).
//
// FBLib reports each motion to vexsim by its id (MotionResult::id, 1 2 3... as motions are
// issued), so the runner only says which ids are a step's: those issued while its call ran.
// When the steps are over it waits for the chassis to settle and says so: every motion the
// route started has ended then (an id that never ran was a preview's, or was cancelled).
//   vexsim: route settled
//
// With VEXSIM_ROUTE_PLAN set it plans the route in place of running it: FBLib's own dry run
// (Chassis::setDryRun, what its selector previews a routine with), each motion waited for
// and no pause kept:
//   vexsim: route plan step N X Y THETA MS RESULT  where the dry run ended step N, how long
//                                                  its motions took in it, how the last ended
//   vexsim: route plan path X Y X Y...             where the dry run went, a point each 50 ms
//   vexsim: route plan ends

namespace vexsim_route {

FBLIB::Chassis& chassis();  // the project's own, defined after this

template <typename T>
void set(const Step& s, const char* key, T& field) {
	const std::string* value = s.option(key);
	if (!value) return;
	if constexpr (std::is_same_v<T, bool>) {
		field = *value == "true";
	} else if constexpr (std::is_same_v<T, FBLIB::TurnDirection>) {
		field = *value == "cw"    ? FBLIB::TurnDirection::CW
		        : *value == "ccw" ? FBLIB::TurnDirection::CCW
		                          : FBLIB::TurnDirection::SHORTEST;
	} else {
		field = static_cast<T>(std::strtod(value->c_str(), nullptr));
	}
}

template <typename Params>
void speeds(const Step& s, Params& p) {
	set(s, "max_speed", p.maxSpeed);
	set(s, "min_speed", p.minSpeed);
	set(s, "tolerance", p.targetTolerance);
}

FBLIB::SwingSide side(const std::string& word) {
	return word == "right" ? FBLIB::SwingSide::Right : FBLIB::SwingSide::Left;
}

// One step, made as an export makes it: nullptr once done, else why it couldn't be.
// ``plan``: in a dry run, where every motion is waited for and a pause isn't kept.
const char* run_step(const Step& s, FBLIB::Chassis& c, bool plan) {
	const std::string* async = s.option("async");
	bool go_on = !plan && async && *async == "true";  // FBLib's default: a call waits for its motion
	auto number = [&s](std::size_t i) { return static_cast<float>(s.number_at(i)); };
	if (s.kind == "wait") {
		if (!plan) pros::delay(static_cast<std::uint32_t>(s.whole_at(0)));
	} else if (s.kind == "wait_until") {
		c.waitUntilDist(number(0));
	} else if (s.kind == "wait_until_done") {
		c.waitUntilSettled();
	} else if (s.kind == "call") {
		if (s.words.empty()) return "no function named";
		return call(s.words[0], Args(s.words, 1));
	} else if (s.kind == "move_to_point") {
		FBLIB::MoveToPointParams p;
		set(s, "forwards", p.forwards);
		speeds(s, p);
		set(s, "early_exit", p.earlyExitRange);
		c.moveToPoint(number(0), number(1), number(2), p, go_on);
	} else if (s.kind == "move_distance") {
		FBLIB::MoveDistanceParams p;
		set(s, "forwards", p.forwards);
		speeds(s, p);
		set(s, "early_exit", p.earlyExitRange);
		c.moveDistance(number(0), number(1), p, go_on);
	} else if (s.kind == "turn_to_heading") {
		FBLIB::TurntoHeadingParams p;
		set(s, "direction", p.direction);
		speeds(s, p);
		c.turnToHeading(number(0), number(1), p, go_on);
	} else if (s.kind == "turn_to_point") {
		FBLIB::TurnToPointParams p;
		set(s, "direction", p.direction);
		speeds(s, p);
		set(s, "offset", p.offset);
		c.turnToPoint(number(0), number(1), number(2), p, go_on);
	} else if (s.kind == "swing_to_heading") {
		FBLIB::SwingParams p;
		set(s, "direction", p.direction);
		speeds(s, p);
		c.swingToHeading(number(0), side(s.words.size() > 1 ? s.words[1] : ""), number(2), p, go_on);
	} else if (s.kind == "move_arc") {
		FBLIB::ArcParams p;
		set(s, "forwards", p.forwards);
		speeds(s, p);
		c.moveArc(number(0), number(1), number(2), number(3), p, go_on);
	} else if (s.kind == "move_boomerang") {
		FBLIB::BoomerangParams p;
		set(s, "forwards", p.forwards);
		speeds(s, p);
		set(s, "heading_tolerance", p.headingTolerance);
		set(s, "lead", p.lead);
		set(s, "lead_decay", p.leadDecay);
		c.moveBoomerang(number(0), number(1), number(2), number(3), p, go_on);
	} else if (s.kind == "move_through") {
#ifdef FBLIB_MOVE_THROUGH
		// x1 y1 x2 y2... timeout: the points its path goes through, which FBLib makes from where
		// the robot is when the motion starts
		if (s.words.size() < 3 || s.words.size() % 2 != 1) return "its points aren't pairs of numbers";
		std::vector<FBLIB::Pose> points;
		for (std::size_t k = 0; k + 2 < s.words.size(); k += 2) points.push_back({number(k), number(k + 1), 0.0f});
		FBLIB::RAMSETEParams p;
		set(s, "b_bar", p.bBar);
		set(s, "zeta", p.zeta);
		speeds(s, p);
		set(s, "heading_tolerance", p.headingTolerance);
		set(s, "lookahead", p.lookaheadDist);
		set(s, "velocity_profile", p.useVelocityProfile);
		set(s, "max_accel", p.maxAccel);
		set(s, "settle_push", p.settlePush);
#ifdef FBLIB_RAMSETE_APPROACH
		set(s, "approach", p.approachDist);
#else
		if (s.option("approach")) return "this project's FBLib is from before a path had an approach";
#endif
		FBLIB::PathParams path;
		set(s, "end_heading", path.endHeading);
		c.moveThrough(points, number(s.words.size() - 1), p, path, go_on);
#else
		return "this project's FBLib is from before it had Chassis::moveThrough()";
#endif
	} else {
		return "this runner doesn't know that kind of step";
	}
	return nullptr;
}

FBLIB::Pose start_pose(const Route& route) {
	return {static_cast<float>(route.start[0]), static_cast<float>(route.start[1]),
	        FBLIB::vexToStdRad(static_cast<float>(route.start[2]))};
}

// The route as FBLib's dry run has it (see above)
void plan(const Route& route, FBLIB::Chassis& c) {
	c.setDryRun(true);
	c.resetDryRunPath();
	c.setPose(start_pose(route));
	for (const Step& s : route.steps) {
		const std::uint32_t before = c.lastMotionId();
		if (const char* failed = run_step(s, c, true)) {
			note("can't run: step %d (%s): %s", s.number, s.kind.c_str(), failed);
			break;
		}
		c.waitUntilSettled();  // (what one of the team's functions started and left running)
		float ms = 0.0f;
		const char* result = "-";
		for (const FBLIB::MotionResult& r : c.recentResults()) {
			if (r.id <= before) continue;
			ms += r.durationMs;
			result = FBLIB::toString(r.exit);
		}
		const FBLIB::Pose p = c.getPose();
		note("plan step %d %.4f %.4f %.4f %.0f %s", s.number, p.x, p.y, FBLIB::stdRadToVexDeg(p.theta), ms, result);
	}
	const std::vector<FBLIB::Pose> path = c.dryRunPath();  // (a pose each 10 ms of the dry run)
	std::string line;
	int held = 0;
	for (std::size_t k = 0; k < path.size(); k++) {
		if (k % 5 != 0 && k + 1 != path.size()) continue;
		char point[48];
		std::snprintf(point, sizeof point, " %.2f %.2f", path[k].x, path[k].y);
		line += point;
		if (++held == 16 || k + 1 == path.size()) {
			note("plan path%s", line.c_str());
			line.clear();
			held = 0;
		}
	}
	c.setDryRun(false);
	c.resetDryRunPath();
	note("plan ends");
}

void run() {
	Route route;
	std::string why;
	if (!read(std::getenv("VEXSIM_ROUTE"), route, why)) {
		note("can't run: %s", why.c_str());
		return;
	}
	FBLIB::Chassis& c = chassis();
	const char* planning = std::getenv("VEXSIM_ROUTE_PLAN");
	if (planning && *planning) {
		plan(route, c);
		return;
	}
	c.setPose(start_pose(route));
	note("starts");
	for (const Step& s : route.steps) {
		// (its motions: the ids from the next one issued, up to the next one after its call)
		note("step %d starts %u", s.number, static_cast<unsigned>(c.lastMotionId() + 1));
		if (const char* failed = run_step(s, c, false)) {
			note("can't run: step %d (%s): %s", s.number, s.kind.c_str(), failed);
			return;
		}
		const FBLIB::Pose p = c.getPose();
		note("step %d called %u %.4f %.4f %.4f", s.number, static_cast<unsigned>(c.lastMotionId() + 1), p.x, p.y,
		     FBLIB::stdRadToVexDeg(p.theta));
	}
	note("ends");
	while (!c.isSettled()) pros::delay(1);
	note("settled");
}

struct Register {
	Register() {
		const char* path = std::getenv("VEXSIM_ROUTE");
		if (path && *path) vexsim_offer_route(run);
	}
} register_route;

}  // namespace vexsim_route
