/*
 * vexsim extras for robot code. On the robot this header doesn't exist, so
 * guard its use:
 *
 *   #if __has_include("vexsim/sim.hpp")
 *   #include "vexsim/sim.hpp"
 *   #endif
 *   ...
 *   #ifdef VEXSIM
 *   vexsim::report_pose(x, y, theta);
 *   #endif
 *
 * `vexsim build` defines VEXSIM=1.
 */
#ifndef _VEXSIM_SIM_HPP_
#define _VEXSIM_SIM_HPP_

#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

extern "C" void vexsim_name_task(const char* label);
extern "C" void vexsim_report_pose(double x_in, double y_in, double theta_deg);
extern "C" void vexsim_set_element(const char* name, int present);
extern "C" void vexsim_sensor_use(const char* report);
extern "C" void vexsim_draw(const char* command);
extern "C" int vexsim_drawing(void);
extern "C" void vexsim_motion(const char* event);
extern "C" int vexsim_run_route(void);
extern "C" void vexsim_setting(const char* line);
// vexsim's logger's (vexsim_log.cpp): `run` runs when vexsim stops the program, its run over
// (nothing does on the robot), before the process ends. It runs outside any task, at the moment
// the run ended: time doesn't move on, so nothing can wait, but the tasks it wakes run until
// each waits again.
extern "C" void vexsim_at_stop(void (*run)(void));

// What this vexsim has beyond its first sim.hpp, for code that builds with older ones too
#define VEXSIM_ROUTES 1      // vexsim::run_route()
#define VEXSIM_SETTINGS 1    // vexsim::setting()
#define VEXSIM_SENSOR_USE 1  // vexsim::sensor_use()
#define VEXSIM_PLAN 1        // vexsim::report_plan()
#define VEXSIM_AT_STOP 1     // vexsim_at_stop(), for vexsim's logger

namespace vexsim {
// Label the calling task in CPU reports without changing its PROS name.
inline void name_task(const char* label) { vexsim_name_task(label); }


/*
 * The task `vexsim bench` asks this program to do, for scenarios whose
 * controller is a PROS project (kind: pros). Poses use the LemLib convention:
 * inches, theta in degrees clockwise from +y.
 */
struct Task {
	std::string type;  // move_to_point, move_to_pose, turn_to_heading, drive or follow; "" outside a benchmark
	double start_x = 0, start_y = 0, start_theta = 0;  // where odometry should start
	double x = 0, y = 0, theta = 0;                    // the target
	bool forwards = true;                              // move_to_point
	double distance = 0;                               // drive: inches along the current heading
	int timeout_ms = 0;                                // the scenario's time limit
	std::string path;  // follow: the reference path as a LemLib path file ("x, y, speed" lines, endData)
	std::vector<std::pair<double, double>> waypoints;  // follow: the scenario's waypoints, the start first
	std::map<std::string, std::string> options;  // the scenario's controller options

	explicit operator bool() const { return !type.empty(); }
	double option(const std::string& key, double fallback) const {
		auto it = options.find(key);
		return it == options.end() ? fallback : std::strtod(it->second.c_str(), nullptr);
	}
};

namespace detail {
inline void parse_numbers(const std::string& text, double* out, int n) {
	std::stringstream in(text);
	std::string item;
	for (int i = 0; i < n && std::getline(in, item, ','); i++) out[i] = std::strtod(item.c_str(), nullptr);
}

// VEXSIM_TASK: key=value pairs separated by ';' (see vexsim/bench/trial.py).
inline Task parse_task(const char* text) {
	Task task;
	if (!text) return task;
	std::stringstream in(text);
	std::string field;
	while (std::getline(in, field, ';')) {
		auto eq = field.find('=');
		if (eq == std::string::npos) continue;
		std::string key = field.substr(0, eq), value = field.substr(eq + 1);
		double v[3] = {0, 0, 0};
		if (key == "type") {
			task.type = value;
		} else if (key == "start") {
			parse_numbers(value, v, 3);
			task.start_x = v[0], task.start_y = v[1], task.start_theta = v[2];
		} else if (key == "target") {
			parse_numbers(value, v, 3);
			task.x = v[0], task.y = v[1], task.theta = v[2];
		} else if (key == "forwards") {
			task.forwards = value != "0";
		} else if (key == "distance") {
			task.distance = std::strtod(value.c_str(), nullptr);
		} else if (key == "timeout_ms") {
			task.timeout_ms = std::atoi(value.c_str());
		} else if (key == "path") {
			std::stringstream points(value);
			std::string point;
			while (std::getline(points, point, ' ')) {
				parse_numbers(point, v, 3);
				std::ostringstream line;
				line << v[0] << ", " << v[1] << ", " << v[2] << "\n";
				task.path += line.str();
			}
			task.path += "endData\n";
		} else if (key == "waypoints") {
			std::stringstream points(value);
			std::string point;
			while (std::getline(points, point, ' ')) {
				parse_numbers(point, v, 2);
				task.waypoints.emplace_back(v[0], v[1]);
			}
		} else if (key.rfind("opt.", 0) == 0) {
			task.options[key.substr(4)] = value;
		}
	}
	return task;
}
}  // namespace detail

/* The benchmark task, from $VEXSIM_TASK; converts to false outside `vexsim bench`. */
inline Task& benchmark_task() {
	static Task task = detail::parse_task(std::getenv("VEXSIM_TASK"));
	return task;
}

/*
 * Show your odometry's pose estimate in the viewer and telemetry (the
 * "estimated pose" trail). LemLib convention: inches, theta in degrees
 * clockwise from +y, so (0, 0, 90) faces +x.
 */
inline void report_pose(double x_in, double y_in, double theta_deg) { vexsim_report_pose(x_in, y_in, theta_deg); }

/*
 * A field element the code picked up, scored or put back: vexsim takes the field config's
 * element of this name off the field (present false) or puts it back (true), if the config
 * lets it change (changes: true); otherwise nothing happens. The simulated mechanisms pick
 * nothing up, so the field changes only as the code says it does.
 */
inline void set_element(const std::string& name, bool present) { vexsim_set_element(name.c_str(), present ? 1 : 0); }

/*
 * Which distance sensors your localizer used, for the browser app: after each update, say for
 * each distance sensor it reads whether that update used the reading ("used") or, in one word,
 * why it didn't. The app then draws the beams of the sensors it left out faint, and its
 * readings say why, live and in recorded runs:
 *
 *   vexsim::sensor_use({{3, "used"}, {7, "obstacle"}, {12, "out_of_range"}});
 *   ...
 *   vexsim::sensor_use({});  // the localizer stopped: every beam is drawn as usual again
 *
 * FBLib's words for why not are obstacle (the beam crosses a disabling obstacle), out_of_range,
 * low_confidence, wall_angle, near_cut and disabled, which the app puts in plain words; it
 * shows any other word as it is (a space in it becomes an underscore). A sensor the list
 * leaves out is drawn as usual. Saying it on every update is fine: only a change reaches
 * vexsim, and saying it costs the code no simulated time.
 */
struct SensorUse {
	int port = 0;     // the distance sensor's smart port, 1-21
	std::string use;  // "used", or in one word why its reading wasn't
};

inline void sensor_use(const std::vector<SensorUse>& sensors) {
	std::string report;  // "3=used 7=obstacle", the line vexsim reads
	for (const SensorUse& sensor : sensors) {
		if (sensor.port < 1 || sensor.port > 21) continue;
		std::string word = sensor.use.empty() ? std::string("unused") : sensor.use.substr(0, 40);
		for (char& c : word)
			if (static_cast<unsigned char>(c) <= ' ') c = '_';
		if (!report.empty()) report += ' ';
		report += std::to_string(sensor.port) + "=" + word;
	}
	vexsim_sensor_use(report.c_str());
}

/*
 * Drawing on the field, to debug with: the browser app (vexsim ui) shows what robot code
 * draws over the field, live and in recorded runs. Shapes go into named layers, which can be
 * shown and hidden one by one. A layer keeps what was drawn into it until it's cleared, so
 * clear it, then draw it again, whenever it changes:
 *
 *   vexsim::draw_clear("mcl");
 *   for (auto& p : particles) vexsim::draw_point("mcl", p.x, p.y);
 *   vexsim::draw_ellipse("mcl", x, y, 2 * std_x, 2 * std_y, 0, vexsim::Color::blue);
 *   vexsim::draw_pose("mcl", x, y, theta, vexsim::Color::blue);
 *
 * Inches in the field's frame (LemLib's x and y), angles as LemLib's: degrees clockwise
 * from +y. Colors are the field's palette, so drawings show in light and dark themes.
 *
 * Where nobody watches (a sweep's trials, a benchmark, a calibration's replays), nothing is
 * drawn and the calls return at once. vexsim::drawing() says which, for code that would
 * rather not work out what to draw:
 *
 *   if (vexsim::drawing()) drawParticles();
 */
enum class Color { violet, blue, orange, aqua, yellow, magenta, green, red, ink, muted };

/* Whether this run shows what the code draws. */
inline bool drawing() { return vexsim_drawing() != 0; }

namespace detail {
inline const char* color_name(Color color) {
	static const char* const names[] = {"violet", "blue",  "orange", "aqua", "yellow",
	                                    "magenta", "green", "red",    "ink",  "muted"};
	int i = static_cast<int>(color);
	return i >= 0 && i < 10 ? names[i] : "violet";
}

// A layer's name as the protocol takes it: one word.
inline std::string layer_name(const std::string& layer) {
	std::string name = layer.empty() ? std::string("debug") : layer.substr(0, 40);
	for (char& c : name)
		if (static_cast<unsigned char>(c) <= ' ') c = '_';
	return name;
}

// "<shape> <layer> <numbers...> <color>"
inline void draw(const char* shape, const std::string& layer, const double* numbers, int n, Color color) {
	if (!vexsim_drawing()) return;
	std::string command = std::string(shape) + " " + layer_name(layer);
	char buf[32];
	for (int i = 0; i < n; i++) {
		std::snprintf(buf, sizeof buf, " %.6g", numbers[i]);
		command += buf;
	}
	command += " ";
	command += color_name(color);
	vexsim_draw(command.c_str());
}
}  // namespace detail

/* Empty a layer, to draw it afresh. */
inline void draw_clear(const std::string& layer) {
	if (vexsim_drawing()) vexsim_draw(("clear " + detail::layer_name(layer)).c_str());
}

/* A dot `size_px` pixels across (it stays that size when the view zooms). */
inline void draw_point(const std::string& layer, double x, double y, Color color = Color::violet, double size_px = 3) {
	const double v[] = {x, y, size_px};
	detail::draw("point", layer, v, 3, color);
}

inline void draw_line(const std::string& layer, double x1, double y1, double x2, double y2, Color color = Color::violet) {
	const double v[] = {x1, y1, x2, y2};
	detail::draw("line", layer, v, 4, color);
}

inline void draw_circle(const std::string& layer, double x, double y, double radius, Color color = Color::violet) {
	const double v[] = {x, y, radius};
	detail::draw("circle", layer, v, 3, color);
}

/* Half-widths `rx` along x and `ry` along y, then turned clockwise by `theta_deg`. */
inline void draw_ellipse(const std::string& layer, double x, double y, double rx, double ry, double theta_deg = 0,
                         Color color = Color::violet) {
	const double v[] = {x, y, rx, ry, -theta_deg};
	detail::draw("ellipse", layer, v, 5, color);
}

/* A pose, as LemLib's (theta in degrees clockwise from +y): a dot with a heading tick. */
inline void draw_pose(const std::string& layer, double x, double y, double theta_deg, Color color = Color::violet) {
	const double v[] = {x, y, 90.0 - theta_deg};
	detail::draw("pose", layer, v, 3, color);
}

inline void draw_text(const std::string& layer, double x, double y, const std::string& text, Color color = Color::ink) {
	if (!vexsim_drawing()) return;
	char buf[80];
	std::snprintf(buf, sizeof buf, " %.6g %.6g %s ", x, y, detail::color_name(color));
	std::string line = text.substr(0, 120);
	for (char& c : line)
		if (c == '\n' || c == '\r') c = ' ';
	vexsim_draw(("text " + detail::layer_name(layer) + buf + line).c_str());
}

/*
 * Motions, for vexsim's reports. A motion library (or your own code) says when a motion
 * starts, with what it aims for, and how it ended; vexsim notes where the robot really was
 * at both moments. `vexsim run --headless` then lists each motion: when it ended, how long it
 * took, how it ended, how far the robot really was from the target, how far the code thought
 * it was, and how fast the robot was still moving. Sweeps (`vexsim sweep`, the app's Sweeps
 * page) sum them up over many runs.
 *
 *   vexsim::motion_started(id, "moveToPoint", {.x = 24, .y = 24, .tolerance_in = 1});
 *   ...
 *   vexsim::motion_ended(id, "settled", vexsim::MotionEnd::settled);
 *
 * The target is in the frame of the pose the code reports (report_pose; LemLib's by itself):
 * inches, theta in degrees clockwise from +y. Leave x and y NaN for a motion with no
 * position to reach (a turn), and theta NaN for one with no heading to end at. Reporting
 * costs the code no simulated time, so a run is the same with and without it.
 */
struct MotionTarget {
	double x = std::numeric_limits<double>::quiet_NaN();  // where it should end (in)
	double y = std::numeric_limits<double>::quiet_NaN();
	double theta = std::numeric_limits<double>::quiet_NaN();  // the heading it should end at
	bool facing = false;  // it should end facing (x, y) instead, `theta` degrees clockwise of it
	double tolerance_in = std::numeric_limits<double>::quiet_NaN();  // how close counts, if it says
	double tolerance_deg = std::numeric_limits<double>::quiet_NaN();
};

/* How a motion ended, as the code sees it. */
enum class MotionEnd {
	settled,  // it arrived and stopped there
	passed,   // it reached its target without stopping (chained into what comes next)
	gave_up,  // it ended without arriving: a timeout, a stall, a cancel, stopped short
};

/* The active reference at t seconds into the benchmark motion, in field inches. */
inline void report_plan(double t, double x, double y) {
	char buf[120];
	std::snprintf(buf, sizeof buf, "plan %.12g %.12g %.12g", t, x, y);
	vexsim_motion(buf);
}

/* In this update the code held its drive to a limit of its own, below what its control law
 * asked for. A benchmark's sat_share counts it beside the motors' own limits. */
inline void report_saturated() { vexsim_motion("saturated"); }

/* A motion started. `id` tells it from the others (any number, new for each motion). */
inline void motion_started(int id, const std::string& name, const MotionTarget& target = {}) {
	char buf[200];
	std::snprintf(buf, sizeof buf, "start %d %d %.6g %.6g %.6g %.6g %.6g ", id, target.facing ? 1 : 0, target.x,
	              target.y, target.theta, target.tolerance_in, target.tolerance_deg);
	vexsim_motion((buf + name.substr(0, 80)).c_str());
}

/* It ended: `result` is the code's own word for how ("settled", "timeout", ...). */
inline void motion_ended(int id, const std::string& result, MotionEnd end = MotionEnd::settled) {
	char buf[40];
	std::snprintf(buf, sizeof buf, "end %d %d ", id, static_cast<int>(end));
	vexsim_motion((buf + result.substr(0, 80)).c_str());
}

/*
 * Routes, for a motion library. vexsim's autonomous maker runs a route (a list of the
 * library's motions, pauses and the team's own functions) through a runner it builds into
 * the program. For LemLib the runner takes the place of the routine autonomous() calls. A
 * library whose own code picks the routine (a selector) runs the route there instead:
 *
 *   if (vexsim::run_route()) return;  // the run has a route, and it ran in the routine's place
 *
 * False, at once, in a run without a route.
 */
inline bool run_route() { return vexsim_run_route() != 0; }

/*
 * Settings, for vexsim's app. Code that takes a value from the run's environment (a gain to
 * tune, the routine to run: `vexsim run --env NAME=value`, a sweep's `vary`) can say so, with
 * the value its own code has for it. The app then offers the program's settings as a form in
 * its run bar, in place of typing NAME=value lines, and its Sweeps page offers them to vary.
 *
 *   vexsim::setting("LATERAL_KP", 10, {.group = "Drive PID"});      // a number
 *   vexsim::setting("USE_MCL", true, {.about = "off: odometry alone"});  // on or off
 *   vexsim::setting("AUTON", "", {.label = "Routine", .choices = {"Left", "Right"}});
 *
 * Say each one as the program starts (by the end of initialize()): vexsim keeps what a
 * program said the last time it ran. Saying one reads nothing (the code still reads the
 * variable itself, with std::getenv) and costs the code no simulated time.
 */
struct SettingInfo {
	std::string label;                 // what the form calls it (empty: the variable's name)
	std::string group;                 // the heading it goes under
	std::string about;                 // a line of what it does
	std::vector<std::string> choices;  // the values it can take, if they are few
};

namespace detail {
inline std::string setting_field(std::string text) {
	for (char& c : text)
		if (static_cast<unsigned char>(c) < ' ') c = ' ';  // (tabs and newlines part the fields)
	return text;
}

inline void say_setting(const std::string& variable, const char* kind, const std::string& value,
                        const SettingInfo& info) {
	std::string line = setting_field(variable) + "\t" + kind + "\t" + setting_field(value) + "\t" +
	                   setting_field(info.label) + "\t" + setting_field(info.group) + "\t" +
	                   setting_field(info.about) + "\t";
	for (const std::string& choice : info.choices) line += setting_field(choice) + "\x1f";
	vexsim_setting(line.c_str());
}
}  // namespace detail

/* A number the code reads from the variable, and the value its code has for it. */
inline void setting(const std::string& variable, double value, const SettingInfo& info = {}) {
	char buf[32];
	std::snprintf(buf, sizeof buf, "%.10g", value);
	detail::say_setting(variable, "number", buf, info);
}
inline void setting(const std::string& variable, float value, const SettingInfo& info = {}) {
	char buf[32];
	std::snprintf(buf, sizeof buf, "%.7g", static_cast<double>(value));  // (as a float says it: 171.9)
	detail::say_setting(variable, "number", buf, info);
}
inline void setting(const std::string& variable, int value, const SettingInfo& info = {}) {
	setting(variable, static_cast<double>(value), info);
}

/* A switch: the variable says on or off (the code decides which other words it takes). */
inline void setting(const std::string& variable, bool value, const SettingInfo& info = {}) {
	detail::say_setting(variable, "flag", value ? "on" : "off", info);
}

/* Text, or with `choices` one of a few values. */
inline void setting(const std::string& variable, const std::string& value, const SettingInfo& info = {}) {
	detail::say_setting(variable, info.choices.empty() ? "text" : "choice", value, info);
}
inline void setting(const std::string& variable, const char* value, const SettingInfo& info = {}) {
	setting(variable, std::string(value ? value : ""), info);
}

}  // namespace vexsim

#endif
