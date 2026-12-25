// Runs tasks that each go through a list of PROS calls, given as text in $VEXSIM_TEST_SCRIPTS, and
// says how each call went (tests/kernel_model.py does the same as the kernel would):
//
//   M 0 1; T name priority repeat start call...; T ...
//
// M: the mutexes, 1 for a recursive one. start: i, created by initialize(), or c, by another task.
#include "main.h"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

namespace vexsim {
std::uint64_t sched_now_us();  // (pros::micros() would be a call of its own)
}

struct Call {
	char letter;
	int a = 0, b = 0;
};
struct Script {
	std::string name;
	int priority, repeat;
	char start;
	std::vector<Call> calls;
	pros::task_t task = nullptr;
	bool created = false;
};
struct TestMutex {
	bool recursive;
	pros::mutex_t mutex;
};
static std::vector<Script> scripts;
static std::vector<TestMutex> mutexes;

static uint32_t timeout(int ms) { return ms < 0 ? TIMEOUT_MAX : ms; }

static void run(void* script);

static int make_call(const Call& call, std::vector<int>& held, uint32_t& last) {
	const auto [letter, a, b] = call;
	const bool of_task = std::strchr("nxsrpjq", letter);
	const pros::task_t task = of_task ? scripts[a].task : nullptr;
	if (of_task && !task) return -1;  // (it isn't there yet)
	switch (letter) {
		case 'd': pros::c::task_delay(a); return 0;
		case 'u': pros::c::task_delay_until(&last, a); return 0;
		case 'm': pros::c::millis(); return 0;
		case 'n': return pros::c::task_notify(task);
		case 'w': return pros::c::task_notify_take(a, timeout(b));
		case 'x': pros::c::task_delete(task); return 0;
		case 's': pros::c::task_suspend(task); return 0;
		case 'r': pros::c::task_resume(task); return 0;
		case 'j': pros::c::task_join(task); return 0;
		case 'q': return pros::c::task_get_state(task);
		case 'p': pros::c::task_set_priority(task, b); return 0;
		case 'c': {
			Script& other = scripts[a];
			if (other.created) return -1;
			other.created = true;
			other.task =
			    pros::c::task_create(run, &other, other.priority, TASK_STACK_DEPTH_DEFAULT, other.name.c_str());
			return 1;
		}
		case 'k': {
			const auto& [recursive, mutex] = mutexes[a];
			if (held[a] && !recursive) return -1;  // (it would wait for itself)
			const bool got = recursive ? pros::c::mutex_recursive_take(mutex, timeout(b))
			                           : pros::c::mutex_take(mutex, timeout(b));
			held[a] += got;
			return got;
		}
		case 'g': {
			const auto& [recursive, mutex] = mutexes[a];
			if (!held[a]) return -1;
			--held[a];
			return recursive ? pros::c::mutex_recursive_give(mutex) : pros::c::mutex_give(mutex);
		}
	}
	return -1;
}

static void run(void* script) {
	Script& self = *static_cast<Script*>(script);
	self.task = pros::c::task_get_current();  // (it may run before the one that creates it goes on)
	std::vector<int> held(mutexes.size());
	uint32_t last = vexsim::sched_now_us() / 1000;
	for (int time = 0; time < self.repeat; ++time) {
		for (std::size_t k = 0; k < self.calls.size(); ++k) {
			const int result = make_call(self.calls[k], held, last);
			printf("%d %d %c %d %d %llu\n", int(&self - scripts.data()), int(k), self.calls[k].letter, result,
			       int(pros::c::task_get_priority(nullptr)), (unsigned long long)vexsim::sched_now_us());
		}
	}
}

void run_scripts() {
	std::istringstream text(std::getenv("VEXSIM_TEST_SCRIPTS"));
	for (std::string part; std::getline(text, part, ';');) {
		std::istringstream words(part);
		std::string word;
		words >> word;
		if (word == "M") {
			for (bool recursive; words >> recursive;) {
				mutexes.push_back({recursive, recursive ? pros::c::mutex_recursive_create() : pros::c::mutex_create()});
			}
			continue;
		}
		Script script;
		words >> script.name >> script.priority >> script.repeat >> script.start;
		while (words >> word) {
			Call call{word[0]};
			std::sscanf(word.c_str() + 1, "%d,%d", &call.a, &call.b);
			script.calls.push_back(call);
		}
		scripts.push_back(script);
	}
	std::vector<int> none;
	uint32_t last = 0;
	for (int k = 0; k < int(scripts.size()); ++k) {
		if (scripts[k].start == 'i') make_call({'c', k}, none, last);
	}
}
