// The routine runner (vexsim/bridge/runner.py): one of an FBLib project's routines run by its
// name, where the robot's code runs its routine (FBLib's AutonSelector::runSelected() asks
// for the run's route, simulator::runRoute(), and runs this in the selected routine's place).
// A routine build appends this to a file it generates, which includes FBLib and the project's
// chassis, and after it defines chassis() and routine().
//
// The routine's own file is compiled from a copy with a marker call before and after each
// top-level statement of the routine's body (on the statement's own lines, so no line
// moves): vexsim_step_begin(N) and vexsim_step_end(N), step N. They say, as the route runner
// does for a route's steps:
//   vexsim: route starts
//   vexsim: route step N starts M            M: the first motion that would be its own
//   vexsim: route step N called M X Y THETA  its statement is over (its motions: up to,
//                                            not with, M); FBLib's pose
//   vexsim: route ends
//   vexsim: route settled                    every motion it started has ended
// FBLib reports each motion to vexsim by its id itself.
//
// With VEXSIM_ROUTE_PLAN set it plans the routine in place of running it: FBLib's own dry
// run of it (Chassis::setDryRun, what its selector previews a routine with), each step's
// motions waited for:
//   vexsim: route plan step N X Y THETA MS RESULT  where the dry run ended step N, how long
//                                                  its motions took in it, how the last ended
//   vexsim: route plan path X Y X Y...             where the dry run went, a point each 50 ms
//   vexsim: route plan ends
// Only the run's own call of the routine is marked: the selector's preview of it (another
// task) says nothing.

#include <atomic>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

extern "C" void vexsim_offer_route(void (*run)(void));

namespace vexsim_routine {

FBLIB::Chassis& chassis();  // the project's own, defined after this
void routine();             // the routine, by its name

void note(const char* format, ...) {
	std::va_list args;
	va_start(args, format);
	std::fputs("vexsim: route ", stdout);
	std::vprintf(format, args);
	std::fputc('\n', stdout);
	std::fflush(stdout);
	va_end(args);
}

bool planning() {
	const char* plan = std::getenv("VEXSIM_ROUTE_PLAN");
	return plan && *plan;
}

std::atomic<pros::task_t> running{nullptr};  // the task running the routine for the run
std::uint32_t before = 0;                    // the last motion issued before a step began

bool marked() {
	const pros::task_t task = running.load();
	return task != nullptr && task == pros::c::task_get_current();
}

void run() {
	FBLIB::Chassis& c = chassis();
	if (planning()) {
		c.setDryRun(true);
		c.resetDryRunPath();
		running = pros::c::task_get_current();
		routine();
		running = nullptr;
		c.waitUntilSettled();  // (what it left running)
		const std::vector<FBLIB::Pose> path = c.dryRunPath();  // (a pose each 10 ms)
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
		return;
	}
	note("starts");
	running = pros::c::task_get_current();
	routine();
	running = nullptr;
	note("ends");
	while (!c.isSettled()) pros::delay(1);
	note("settled");
}

struct Register {
	Register() { vexsim_offer_route(run); }
} register_routine;

}  // namespace vexsim_routine

// The markers are outside vexsim_routine, beside the project's own names (its headers are
// included above): each of vexsim_routine's names is written in full, since a project's
// global of the same name (the team's six-bar program's chassis is a global `chassis`)
// would make one that a using-directive brings in ambiguous.

extern "C" void vexsim_step_begin(int number) {
	if (!vexsim_routine::marked()) return;
	FBLIB::Chassis& c = vexsim_routine::chassis();
	vexsim_routine::before = c.lastMotionId();
	if (!vexsim_routine::planning()) {
		vexsim_routine::note("step %d starts %u", number, static_cast<unsigned>(vexsim_routine::before + 1));
	}
}

extern "C" void vexsim_step_end(int number) {
	if (!vexsim_routine::marked()) return;
	FBLIB::Chassis& c = vexsim_routine::chassis();
	if (vexsim_routine::planning()) {
		c.waitUntilSettled();  // (what one of the team's functions started and left running)
		float ms = 0.0f;
		const char* result = "-";
		for (const FBLIB::MotionResult& r : c.recentResults()) {
			if (r.id <= vexsim_routine::before) continue;
			ms += r.durationMs;
			result = FBLIB::toString(r.exit);
		}
		const FBLIB::Pose p = c.getPose();
		vexsim_routine::note("plan step %d %.4f %.4f %.4f %.0f %s", number, p.x, p.y, FBLIB::stdRadToVexDeg(p.theta),
		                     ms, result);
		return;
	}
	const FBLIB::Pose p = c.getPose();
	vexsim_routine::note("step %d called %u %.4f %.4f %.4f", number, static_cast<unsigned>(c.lastMotionId() + 1), p.x,
	                     p.y, FBLIB::stdRadToVexDeg(p.theta));
}
