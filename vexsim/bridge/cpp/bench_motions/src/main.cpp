// vexsim's own motions as a benchmark controller: `kind: vexsim_motions` in a scenario
// (docs/benchmarking.md). vexsim builds this project with the motions library exactly as an
// export copies it into a team's project (vexsim/motions.hpp), and each trial's task
// (vexsim::benchmark_task()) says what the robot is, from its config: its drive's ports,
// gearing, wheels and track, its tracking wheels and IMU, and the model of its drive that an
// export writes (vexsim/bench/motions.py). The chassis is a LemLib one, as an export's is.
// autonomous() follows the task's waypoints with Motions::ramsete, as a route's step does, and
// returns when that motion ends.
//
// Options (a scenario controller's `options:`):
//   ltv: False has RAMSETE keep the robot on its plan, in place of the LTV regulator, as either of
//     its gains does: b_bar (2; b = b_bar / W^2, W the track in metres; or b itself, in 1/m^2,
//     deprecated) and zeta (0.7)
//   brake: coast, brake or hold, the drive's brake mode (PROS's coast by default)
//   odometry: tracking_wheels (the robot's, where it has them) or drive (its motors' encoders)
//   kS, kV, kA, kT, kP, maxVelocity, maxAccel, maxLateralAccel: the drive model's, in place of
//     the one vexsim works out from the robot's config

#include <cstdint>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

#include "main.h"

#include "lemlib/api.hpp"
#include "vexsim/motions.hpp"
#include "vexsim/sim.hpp"

namespace {

// The option `key` as written, or `fallback`
std::string word(const vexsim::Task& task, const std::string& key, const std::string& fallback = "") {
	auto it = task.options.find(key);
	return it == task.options.end() ? fallback : it->second;
}

// Text split at `separator`, empty parts left out
std::vector<std::string> split(const std::string& text, char separator) {
	std::vector<std::string> out;
	std::stringstream in(text);
	std::string part;
	while (std::getline(in, part, separator)) {
		if (!part.empty()) out.push_back(part);
	}
	return out;
}

std::vector<double> numbers(const std::string& text) {
	std::vector<double> out;
	for (const std::string& part : split(text, ',')) out.push_back(std::strtod(part.c_str(), nullptr));
	return out;
}

std::vector<std::int8_t> ports(const std::string& text) {
	std::vector<std::int8_t> out;
	for (double port : numbers(text)) out.push_back(static_cast<std::int8_t>(port));
	return out;
}

pros::MotorGearset gearset(const std::string& cartridge) {
	if (cartridge == "red") return pros::MotorGearset::red;
	if (cartridge == "blue") return pros::MotorGearset::blue;
	return pros::MotorGearset::green;  // green's 200 rpm, and the 5.5W motor's
}

// A tracking wheel, "port,diameter,offset" (a negative port reverses it, as PROS has it)
lemlib::TrackingWheel* tracking_wheel(const std::string& text) {
	std::vector<double> v = numbers(text);
	if (v.size() < 3) return nullptr;
	auto* encoder = new pros::Rotation(static_cast<std::int8_t>(v[0]));
	return new lemlib::TrackingWheel(encoder, static_cast<float>(v[1]), static_cast<float>(v[2]));
}

float number(const vexsim::Task& task, const std::string& key, double fallback) {
	return static_cast<float>(task.option(key, fallback));
}

lemlib::Chassis* chassis = nullptr;
vexsim::Motions* motions = nullptr;

}  // namespace

// The robot is made from the task, which is there from the start (in the environment), so that
// it calibrates in initialize(), before the trial's clock starts, as a robot's does.
void initialize() {
	vexsim::Task& task = vexsim::benchmark_task();
	if (!task) return;
	// For a mixed side, leave each simulated port at its physical gearset. Declaring
	// a single blue cartridge for the group would also request it on the 200 rpm motors.
	pros::MotorGearset cartridge = word(task, "motors_5_5w").empty()
	                                  ? gearset(word(task, "cartridge", "green"))
	                                  : pros::MotorGearset::invalid;
	auto* left = new pros::MotorGroup(ports(word(task, "left")), cartridge);
	auto* right = new pros::MotorGroup(ports(word(task, "right")), cartridge);
	const float track = number(task, "track_width", 12);
	lemlib::Drivetrain drivetrain(left, right, track, number(task, "wheel_diameter", 3.25),
	                              number(task, "rpm", 450), 2);

	// Odometry: the robot's tracking wheels, or (with none, or odometry: drive) LemLib's own
	// from the drive's motor encoders. And its IMU, if it has one.
	lemlib::TrackingWheel* vertical[2] = {nullptr, nullptr};
	lemlib::TrackingWheel* horizontal[2] = {nullptr, nullptr};
	if (word(task, "odometry", "tracking_wheels") != "drive") {
		std::vector<std::string> v = split(word(task, "vertical"), '|');
		std::vector<std::string> h = split(word(task, "horizontal"), '|');
		for (std::size_t i = 0; i < 2; i++) {
			if (i < v.size()) vertical[i] = tracking_wheel(v[i]);
			if (i < h.size()) horizontal[i] = tracking_wheel(h[i]);
		}
	}
	const int imu_port = static_cast<int>(task.option("imu", 0));
	pros::Imu* imu = imu_port > 0 ? new pros::Imu(static_cast<std::uint8_t>(imu_port)) : nullptr;
	lemlib::OdomSensors sensors(vertical[0], vertical[1], horizontal[0], horizontal[1], imu);

	// LemLib's own motions aren't used here: its example gains
	lemlib::ControllerSettings linear(10, 0, 3, 3, 1, 100, 3, 500, 20);
	lemlib::ControllerSettings angular(2, 0, 10, 3, 1, 100, 3, 500, 0);
	chassis = new lemlib::Chassis(drivetrain, linear, angular, sensors);
	chassis->calibrate();

	const std::string brake = word(task, "brake", "coast");
	const pros::MotorBrake mode = brake == "hold"    ? pros::MotorBrake::hold
	                              : brake == "brake" ? pros::MotorBrake::brake
	                                                 : pros::MotorBrake::coast;
	left->set_brake_mode_all(mode);
	right->set_brake_mode_all(mode);

	// The model of the drive an export writes for this robot, as the export writes it
	vexsim::Drive drive;
	drive.kS = number(task, "kS", 0);
	drive.kV = number(task, "kV", 0);
	drive.kA = number(task, "kA", 0);
	drive.kT = number(task, "kT", 0);
	drive.kP = number(task, "kP", 0);
	drive.maxVelocity = number(task, "maxVelocity", 0);
	drive.maxAccel = number(task, "maxAccel", 0);
	drive.maxLateralAccel = number(task, "maxLateralAccel", 0);
	motions = new vexsim::Motions(*chassis, drive);
	motions->bBar = number(task, "b_bar", NAN);
	motions->b = number(task, "b", NAN);
	motions->zeta = number(task, "zeta", NAN);
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
	vexsim::Task& task = vexsim::benchmark_task();
	if (!task || motions == nullptr) return;
	chassis->setPose(task.start_x, task.start_y, task.start_theta);
	if (task.type != "follow" || task.waypoints.size() < 2) return;
	std::vector<vexsim::Waypoint> points;
	for (std::size_t i = 1; i < task.waypoints.size(); i++) {
		points.push_back({task.waypoints[i].first, task.waypoints[i].second});
	}
	vexsim::motion_started(0, "ramsete", {.x = points.back().x, .y = points.back().y, .tolerance_in = 0.5});
	vexsim::PathParams params;
	params.ltv = word(task, "ltv", "True") == "True";
	params.c2 = word(task, "c2") == "True";
	params.maxVolts = number(task, "maxVolts", 10.5);
	const auto cut = static_cast<std::size_t>(number(task, "split", 0));
	const auto start = pros::millis();
	motions->planOffsetMs = 0;
	vexsim::MotionResult result;
	if (cut > 0 && cut < points.size()) {
		params.endVelocity = number(task, "endVelocity", 0);
		std::vector<vexsim::Waypoint> first(points.begin(), points.begin() + cut);
		result = motions->ramsete(first, task.timeout_ms, params, false);
		points.erase(points.begin(), points.begin() + cut);
		motions->planOffsetMs = pros::millis() - start;
		params.startVelocity = params.endVelocity;
		params.endVelocity = 0;
	}
	if (!cut || result.status == vexsim::MotionStatus::PASSED || result.status == vexsim::MotionStatus::SETTLED)
		result = motions->ramsete(points, task.timeout_ms - static_cast<int>(pros::millis() - start), params, false);
	vexsim::motion_ended(0, result.name(), result.status == vexsim::MotionStatus::SETTLED
	                                          ? vexsim::MotionEnd::settled : vexsim::MotionEnd::gave_up);
}

void opcontrol() {}
