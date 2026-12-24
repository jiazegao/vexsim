// vexsim's motions for a LemLib 0.5 chassis: RAMSETE along a smooth path through points, and an
// arc of a given radius through a given angle, each planned on a speed profile
// (vexsim/trajectory.hpp) and driven with a feedforward model of the drive, corrected by RAMSETE
// from the chassis' odometry. They queue with LemLib's own motions, as LemLib's motions queue
// with each other, and chassis.waitUntil(), waitUntilDone() and cancelMotion() work on them.
//
//   vexsim::Motions motions(chassis, {.kS = 0.9, .kV = 0.16, .kA = 0.03});
//   chassis.setPose(0, 0, 0);
//   motions.ramsete({{24, 24}, {48, 0}}, 3000);              // through (24, 24) to (48, 0)
//   motions.moveArc(18, -90, 2000, {.forwards = false});    // 18 in back, turning 90 degrees left
//
// Poses and headings are LemLib's: inches, and degrees clockwise from +y. vexsim's autonomous
// maker writes these calls when it exports a route; this file is a copy of vexsim's, to read
// and change as you like.
#pragma once
#define VEXSIM_HAS_PROFILE_OPTIONS 1

#define VEXSIM_HAS_MOTION_RESULTS 1  // route runner also supports earlier exported copies

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include "lemlib/api.hpp"
#include "vexsim/trajectory.hpp"

namespace vexsim {

/** How the drive answers voltage, each side on its own: volts = kS * sign(v) + kV * v + kA * a,
 * for the side's wheel speed v (in/s) and acceleration a (in/s^2), and kT more on the outside of a
 * turn (less on the inside) against the wheels' scrub; and kP more volts for each in/s its wheels
 * are slower than that (from its motors' speeds), for what the model leaves out. And the limits
 * the motions plan within. vexsim works them out from the robot's config; its Calibrate page fits
 * them to a real robot's log. One left at 0 takes the default after it. */
struct Drive {
	float kS = 0;               // volts that get it moving
	float kV = 0;               // volts per in/s (0: 12 volts at the drivetrain's top speed)
	float kA = 0;               // volts per in/s^2
	float kT = 0;               // volts each side pushes against the scrub in a turn
	float kP = 0;               // volts per in/s the wheels are behind (0: 4 kV)
	float maxVelocity = 0;      // in/s, either side's wheels (0: 80% of the drivetrain's top speed)
	float maxAccel = 0;         // in/s^2, speeding up and slowing down (0: 120)
	float maxLateralAccel = 0;  // in/s^2, turning at speed: speed squared times curvature (0: 20)
	float maxLead = 2;          // in, before the plan slows to let the robot catch up
};

enum class MotionStatus { SETTLED, PASSED, STALLED, TIMEOUT, CANCELLED, RUNNING };

struct MotionResult {
	MotionStatus status = MotionStatus::RUNNING;  // async launch, or no completed motion yet
	double errorIn = 0;         // odometry to target, including cross-track error
	double exitSpeedInS = 0;    // distance travelled over the last 30 ms
	std::uint32_t durationMs = 0;
	double maxLagIn = 0;        // largest distance behind the plan along its tangent
	const char* name() const;
};

struct SettleParams {
	double tolerance = 0.5;       // inches
	double stopSpeed = 2;         // in/s
	std::uint32_t smallMs = 60;
	double largeTolerance = 1.5;  // inches
	std::uint32_t largeMs = 200;
	std::uint32_t timeoutMs = 750;
};

struct ArcParams {
	bool forwards = true;
	float maxVelocity = 0;
	float maxAccel = 0;
	float bBar = NAN;  // override the Motions gains for just this motion
	float zeta = NAN;
	bool settle = true;
	bool timeScaling = true;
	float maxLateralAccel = 0;  // in/s², zero inherits the drive
	float maxVolts = 10.5;
	float startVelocity = NAN;  // unsigned in/s, default measured
	float endVelocity = 0;      // positive leaves the drive running for the next motion
	bool c2 = false;
	bool ltv = false;
};

struct PathParams {
	bool forwards = true;
	float maxVelocity = 0;
	float maxAccel = 0;
	float endHeading = NAN;  // LemLib degrees, NAN follows the final stretch
	float bBar = NAN;
	float zeta = NAN;
	bool settle = true;
	bool timeScaling = true;
	float maxLateralAccel = 0;  // in/s², zero inherits the drive
	float maxVolts = 10.5;
	float startVelocity = NAN;  // unsigned in/s, default measured
	float endVelocity = 0;      // positive leaves the drive running for the next motion
	bool c2 = false;
	bool ltv = false;
};

/** Async calls copy the gains, options and path when called. They return RUNNING.
 * After chassis.waitUntilDone(), last() has the completed result. Blocking calls return it
 * directly. The timeout covers tracking and settling together, in milliseconds. */
class Motions {
	public:
	Motions(lemlib::Chassis& chassis, Drive drive) : chassis(chassis), drive(drive) {}

	MotionResult moveArc(float radius, float degrees, int timeout, ArcParams params = {}, bool async = true);
	MotionResult ramsete(const std::vector<Waypoint>& points, int timeout, PathParams params = {}, bool async = true);
	MotionResult settle(double x, double y, SettleParams params = {});
	MotionResult last() const;
	Limits limits() const;

	float bBar = 2.0f;  // dimensionless, divided by the squared track width in metres
	float zeta = 0.7f;
	float b = NAN;      // deprecated absolute gain (1/m^2), overrides bBar when set
#ifdef VEXSIM
	std::uint32_t planOffsetMs = 0;  // elapsed time of earlier segments in one bench task
#endif
	std::function<void(const MotionResult&)> onEnd;  // optional, called before the queue advances

	private:
	struct History {
		pros::Mutex mutex;
		MotionResult result;
	};
	std::shared_ptr<History> history = std::make_shared<History>();
	MotionResult finish(MotionResult result, bool passing = false);
	MotionResult follow(const Trajectory& plan, int timeout, bool settle, bool scale, double gain,
	                    double damping, SettleParams params = {}, bool ltv = false);
	lemlib::Chassis& chassis;
	Drive drive;
};

}  // namespace vexsim
