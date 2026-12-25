// vexsim robot host: shared declarations between the scheduler, the device
// layer and the protocol loop. Not visible to robot code.
#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <string>
#include <vector>

namespace vexsim {

constexpr std::uint64_t NEVER = UINT64_MAX;

enum class TaskState { ready, running, blocked, suspended, deleted };
enum class Wait { none, delay, mutex, notify };

struct SimMutex;

// The PROS calls that a slice's marks count apart: taking a mutex, giving one, and the rest.
enum class Call { other, take, give };
// How much of a slice's CPU time was gone at one of its PROS calls: the nth of its kind, from 1
// (`call`: n, and CALL_KIND times the kind).
constexpr std::uint32_t CALL_KIND = 1000000;
struct Mark {
	std::uint32_t call;
	std::uint64_t spent;  // measured: ns. In a cost table: us on the Brain
};

// The work a task does between two waits, and the CPU time it took.
struct Slice {
	std::uint64_t at = 0, end = 0;  // from when it could begin (us)
	std::uint64_t spent = 0;        // as a Mark's
	std::uint32_t calls = 0;
	std::vector<Mark> marks;
};

// A task of the recording that a replay (--cpu charge) takes its costs from.
struct Recorded {
	std::string name;
	std::vector<Slice> slices;
	bool taken = false;  // a task of this run has it
};

// One PROS task. Never freed, so task handles stay valid forever (as in PROS,
// where a deleted task's handle reads as E_TASK_STATE_DELETED).
struct Tcb {
	std::uint32_t id = 0;
	std::string name;
	std::string label;  // what CPU reports call it, if not that
	std::uint32_t priority = 8;  // what it runs at: its own, or in a replay one it has inherited
	std::uint32_t own_priority = 8;
	std::uint32_t mutexes = 0;  // how many it holds
	TaskState state = TaskState::ready;
	Wait wait = Wait::none;
	std::uint64_t wake_us = NEVER;  // when a delay or a timed wait ends
	std::uint64_t ready_us = 0;     // when it last became ready
	std::uint64_t seq = 0;          // ready-queue order within a priority (blocked: since when)
	bool listed = false;            // a replay: it's on its priority's list of ready tasks
	SimMutex* waiting_on = nullptr;
	std::vector<Tcb*> joiners;  // those to notify when it ends (join())
	bool timed_out = false;
	// how often it let its equals go first (delay(0)) at one moment, and which that was
	std::uint32_t turns = 0;
	std::uint64_t turns_us = 0;
	std::uint32_t notify_value = 0;
	bool notify_pending = false;
	std::uint32_t spin = 0;  // PROS calls since the task last blocked
	std::condition_variable cv;
	void (*fn)(void*) = nullptr;
	void* arg = nullptr;
	// a task the route runner follows (vexsim_follow_tasks): LemLib's async motions
	bool followed = false;
	bool follow_ended = false;  // its end was reported
	std::uint32_t follow_serial = 0;
	// its CPU time, with accounting on (see scheduler.cpp)
	std::vector<Slice> slices;  // done
	Slice slice;                // under way, if `working`
	bool working = false;
	std::array<std::uint32_t, 3> points{};  // the slice's PROS calls so far, as its marks count them
	// measured: the thread's clock when it last went on, and what it ran for before that (cycles);
	// what measuring took of that, and when a mark was last thought of (ns); the marks so far
	std::uint64_t clock = 0, ran = 0, checked = 0;
	double overhead = 0;
	std::vector<Mark> marks;
	// replayed: the recorded task and slice, and how many of that one's marks are passed; the work
	// the simulated processor was given of the slice, and what's left of that (us)
	Recorded* recorded = nullptr;
	const Slice* cost = nullptr;
	std::size_t mark = 0;
	std::uint64_t charged = 0, remaining = 0;
	bool interrupted = false;  // a task of a higher priority ran in the middle of its work
};

struct SimMutex {
	Tcb* owner = nullptr;
	std::uint32_t count = 0;
	bool recursive = false;
	std::vector<Tcb*> waiters;  // highest priority first, then FIFO
};

// --- scheduler (scheduler.cpp) ---------------------------------------------------------
// Account for the tasks' CPU time: measure it, or replay a recording's (`charge`)
void cpu_init(bool charge);
void cpu_task(const char* name);    // a task of the recording,
void cpu_costs(const char* slices);  // and its slices' costs
std::string cpu_profile();
void sched_configure(std::uint32_t spin_calls_per_ms, std::uint32_t busy_timeout_ms);
bool sched_replays();
std::uint64_t sched_now_us();
// Advance to `now_us` (a replay does the work that takes until then) and make every task due
// by then ready.
void sched_wake(std::uint64_t now_us);
// Run ready tasks until all are blocked (in a replay, or at work). Returns the next time a task
// needs to run, or NEVER.
std::uint64_t sched_run();
// The run is over: what still runs takes no time, in a replay either.
void sched_stop();
// Start a competition function as the competition task, deleting the previous one.
void sched_start_competition_task(void (*fn)(), const char* task_name, std::uint32_t serial);
Tcb* current_task();
// Every PROS API call: a task that makes many calls without blocking is charged
// simulated time (one tick per `spin_calls_per_ms` calls), as a busy loop would be.
void api_call();

// --- host (host.cpp) -------------------------------------------------------------------
// Queue a protocol message for the current reply. Only the baton holder calls it.
void host_emit(const std::string& line);
void host_warn_once(const std::string& key, const std::string& message);
void host_drain_console();
[[noreturn]] void host_busy(const Tcb* task, double seconds);
// An exception escaped a task: report it as a crash (on the V5 it would end the program).
[[noreturn]] void host_uncaught_exception(const char* what);

// --- devices (devices.cpp) -------------------------------------------------------------
void devices_register(int port, const std::string& kind, const std::string& detail);
void devices_ready();
bool is_reading(const std::string& line);
void devices_reading(const char* line);
void devices_set_competition(std::uint8_t status);
void devices_flush_commands();  // emit pending motor commands into the reply
void devices_poll_pose();       // report a library's odometry pose (LemLib), if it has one

// usd.cpp: the folder that stands in for the SD card (VEXSIM_SD_DIR; null: no card), and
// where a /usd/ path opens in it
const char* usd_folder();
std::string usd_path(const char* path);

}  // namespace vexsim
