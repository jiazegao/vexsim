// vexsim's route runner (vexsim/bridge/runner.py): the steps of the route VEXSIM_ROUTE names,
// made as an export of the route makes them. A route build appends this to a file it
// generates, which includes the project's headers, then the part for the route's motion
// library (lemlib.cpp, fblib.cpp), and then defines chassis(), call() and the tables of the
// team's functions after it.
//
// The route is a text file, a line for each thing:
//   vexsim-route 1
//   start X Y THETA                          the pose the routine starts by setting
//   drive KS KV KA KT KP MAXV MAXA MAXLAT    the vexsim::Drive vexsim's own motions drive with
//   N move_to_point X Y TIMEOUT [KEY=VALUE]  a motion: its target (a swing's locked side
//   N turn_to_heading THETA TIMEOUT ...      after it), timeout, options and async
//   N move_arc RADIUS DEGREES TIMEOUT ...    vexsim's own motions (vexsim/motions.hpp)
//   N ramsete X1 Y1 X2 Y2... TIMEOUT ...
//   N move_ramsete X1 Y1 T1 X2 Y2 T2... TIMEOUT ...   FBLib's path, written out: its poses
//   N call NAME [ARGUMENT]...                one of the team's functions
//   N wait MS | N wait_until DISTANCE | N wait_until_done
//
// It says what it does on the console, for vexsim (bridge/program.py):
//   vexsim: route starts
//   vexsim: route step N starts M            M: the first motion that would be its own
//   vexsim: route step N called M X Y THETA  the step's call returned (its motions: up to,
//                                            not with, M); the library's pose
//   vexsim: route motion K starts            a motion started (LemLib: its task, K from 0)
//   vexsim: route motion K ends X Y THETA    and it ended
//   vexsim: route ends
//   vexsim: route can't run: WHY
// LemLib starts each async motion's task while it holds its chassis' motion mutex, so the
// tasks created then are the motions (vexsim_follow_tasks, in the runtime's scheduler). A
// library that reports its motions to vexsim (vexsim::motion_started, as FBLib does) numbers
// them itself, and vexsim reads when each started and ended from those reports.

#include <atomic>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

extern "C" {
void vexsim_set_route(void (*run)(void));
void vexsim_offer_route(void (*run)(void));
void vexsim_follow_tasks(void* mutex, void (*started)(std::uint32_t), void (*ended)(std::uint32_t));
std::uint32_t vexsim_followed_count(void);
}

namespace vexsim_route {

void note(const char* format, ...) {
	std::va_list args;
	va_start(args, format);
	std::fputs("vexsim: route ", stdout);
	std::vprintf(format, args);
	std::fputc('\n', stdout);
	std::fflush(stdout);
	va_end(args);
}

// A step: its number, kind, words in order, and key=value options
struct Step {
	int number = 0;
	std::string kind;
	std::vector<std::string> words;
	std::vector<std::pair<std::string, std::string>> options;

	const std::string* option(const char* key) const {
		for (const auto& [k, v] : options)
			if (k == key) return &v;
		return nullptr;
	}
	double number_at(std::size_t i) const { return i < words.size() ? std::strtod(words[i].c_str(), nullptr) : 0.0; }
	int whole_at(std::size_t i) const { return static_cast<int>(number_at(i)); }
};

template <typename E>
struct Named {
	const char* name;
	E value;
};

// A call's arguments, each read as its parameter's type
class Args {
	const std::vector<std::string>& words;
	std::size_t first;
	mutable std::string problem;

	public:
	Args(const std::vector<std::string>& words, std::size_t first) : words(words), first(first) {}
	std::size_t size() const { return words.size() - first; }
	const char* why() const { return problem.c_str(); }

	// false if argument i doesn't read as a T; one that isn't given leaves ``out`` as it was
	template <typename T>
	bool get(std::size_t i, T& out) const {
		if (i >= size()) return true;
		const std::string& text = words[first + i];
		char* end = nullptr;
		if constexpr (std::is_same_v<T, bool>) {
			if (text != "true" && text != "false") return fail(i, "true or false");
			out = text == "true";
		} else if constexpr (std::is_integral_v<T>) {
			long long value = std::strtoll(text.c_str(), &end, 10);
			if (end == text.c_str() || *end) return fail(i, "a whole number");
			out = static_cast<T>(value);
		} else {
			double value = std::strtod(text.c_str(), &end);
			if (end == text.c_str() || *end) return fail(i, "a number");
			out = static_cast<T>(value);
		}
		return true;
	}

	template <typename E, std::size_t N>
	bool get(std::size_t i, E& out, const Named<E> (&values)[N]) const {
		if (i >= size()) return true;
		for (const Named<E>& v : values) {
			if (words[first + i] == v.name) {
				out = v.value;
				return true;
			}
		}
		return fail(i, "one of its enum's values");
	}

	private:
	bool fail(std::size_t i, const char* wanted) const {
		problem = "argument " + std::to_string(i + 1) + " (" + words[first + i] + ") isn't " + wanted;
		return false;
	}
};

// The team's function ``name`` with ``args``: nullptr once called, else why it wasn't
const char* call(const std::string& name, const Args& args);

std::vector<std::string> split(const char* line) {
	std::vector<std::string> words;
	std::string word;
	for (const char* c = line; *c; c++) {
		if (*c == ' ' || *c == '\t' || *c == '\n' || *c == '\r') {
			if (!word.empty()) words.push_back(word);
			word.clear();
		} else {
			word += *c;
		}
	}
	if (!word.empty()) words.push_back(word);
	return words;
}

// A route as its file has it
struct Route {
	std::vector<Step> steps;
	double start[3] = {0, 0, 0};
	std::vector<std::string> drive;  // the drive line's numbers, as written (none: no line)
};

bool read(const char* path, Route& route, std::string& why) {
	std::FILE* file = path ? std::fopen(path, "r") : nullptr;
	if (!file) {
		why = std::string("can't open ") + (path ? path : "the route");
		return false;
	}
	bool header = false;
	std::string line;  // (a written-out path's line is as long as its path)
	char part[4096];
	while (std::fgets(part, sizeof part, file)) {
		line += part;
		if (line.empty() || line.back() != '\n') {
			if (!std::feof(file)) continue;  // the rest of the line is still to come
		}
		std::vector<std::string> words = split(line.c_str());
		line.clear();
		if (words.empty()) continue;
		if (!header) {
			header = words.size() == 2 && words[0] == "vexsim-route" && words[1] == "1";
			if (!header) break;
		} else if (words[0] == "start" && words.size() == 4) {
			for (int k = 0; k < 3; k++) route.start[k] = std::strtod(words[k + 1].c_str(), nullptr);
		} else if (words[0] == "drive" && words.size() == 9) {
			route.drive.assign(words.begin() + 1, words.end());
		} else if (words.size() >= 2) {
			Step step;
			step.number = std::atoi(words[0].c_str());
			step.kind = words[1];
			for (std::size_t k = 2; k < words.size(); k++) {
				std::size_t eq = words[k].find('=');
				if (eq == std::string::npos) {
					step.words.push_back(words[k]);
				} else {
					step.options.emplace_back(words[k].substr(0, eq), words[k].substr(eq + 1));
				}
			}
			route.steps.push_back(step);
		}
	}
	std::fclose(file);
	if (!header) why = std::string(path) + " isn't a route this runner reads";
	return header;
}

}  // namespace vexsim_route
