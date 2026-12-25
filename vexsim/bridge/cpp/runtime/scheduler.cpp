// vexsim robot host: lockstep task scheduler behind the PROS rtos API.
//
// Every PROS task is a host thread, but exactly one thread runs at a time: a
// task runs until it blocks (delay, mutex, notification), then hands the
// baton back to the host thread, which picks the next ready task by priority
// and then by the order tasks became ready, as FreeRTOS does on the V5. Time
// stands still while tasks run and only moves when the host is told to
// (RUN <time>), so a run is deterministic at any wall-clock speed.
//
// The time the code would take on a Brain is measured, or taken.
//
// Measuring it (CPU measure) changes nothing else. A slice, the work a task does between two
// waits, is timed on its thread's own clock, with marks of how much was gone at its PROS calls.
//
// Taking it (CPU charge) replays the slices of a recording. The code still runs at once, up to
// its next PROS call. Where the recording has a mark, a simulated processor first does the work
// up to there, by FreeRTOS's rules (the highest priority first, equals in turns of a tick), and
// only then does the call take place. So a slice reads its sensors as it starts, and drives its
// motors once it has had the time to work out how.

#include "kernels.hpp"
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <time.h>
#endif
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <mutex>
#include <sstream>
#include <thread>

#include "internal.hpp"
#include "pros/rtos.h"

namespace vexsim {
namespace {

constexpr std::uint64_t TICK_US = 1000;  // PROS sets FreeRTOS's tick to 1 kHz
constexpr std::uint64_t MARK_NS = 2000;  // no two marks are closer: some 50 us on a Brain
// The kernel has 16 priorities, 0 to 15. PROS's TASK_PRIORITY_MAX, 16, is one too many
constexpr std::uint32_t HIGHEST_PRIORITY = TASK_PRIORITY_MAX - 1;

// The ready tasks of one priority in a replay (the one at work with them), listed as FreeRTOS lists
// them (list.c): in a ring, with an index at the one that had the processor last. The next has it
// next, and a task that becomes ready comes in just before the index.
struct ReadyList {
	std::vector<Tcb*> ring{nullptr};  // (the end of the list is a place in it too)
	std::size_t index = 0;

	void add(Tcb* t) {
		if (index == 0) {
			ring.push_back(t);
		} else {
			ring.insert(ring.begin() + index++, t);
		}
	}
	void remove(Tcb* t) {
		const auto at = std::find(ring.begin(), ring.end(), t);
		if (static_cast<std::size_t>(at - ring.begin()) <= index) --index;
		ring.erase(at);
	}
	std::size_t size() const { return ring.size() - 1; }
	Tcb* next() {
		do {
			index = (index + 1) % ring.size();
		} while (!ring[index]);
		return ring[index];
	}
};

struct Sched {
	std::mutex m;
	std::condition_variable host_cv;
	Tcb* running = nullptr;  // the baton; nullptr while the host thread holds it
	std::vector<Tcb*> tasks;
	std::uint64_t now_us = 0;
	std::uint64_t seq = 0;
	std::uint32_t next_id = 1;
	std::uint32_t spin_limit = 1000;
	std::uint32_t busy_timeout_ms = 5000;
	Tcb* competition = nullptr;
	std::uint32_t competition_serial = 0;
	std::string origin;  // the function creating the next task, if that will have no name
	// PROS's mutex for who joins whom, and those that the task that has it is still to notify
	SimMutex joins;
	std::vector<Tcb*> to_notify;

	bool measure = false;
	double cycle_ns = 1.0;  // how long a cycle of thread_clock() is
	// what measuring takes: reading that clock, a point(), and more for one that thinks of a mark
	double read_ns = 0, point_ns = 0, mark_ns = 0;
	double kernels[vexsim_cpu::count]{};

	bool replay = false;
	bool over = false;          // the run is: nothing takes time any more
	std::uint64_t horizon = 0;  // how far the simulated processor may work
	std::array<ReadyList, HIGHEST_PRIORITY + 1> ready;
	Tcb* current = nullptr;  // who has the processor,
	bool yields = false;     // and whether it's another's turn
	std::vector<Recorded> recorded;
	std::size_t matched = 0;  // how many of `tasks` were looked for among those
};

Sched& S() {
	static Sched* s = new Sched();  // never destroyed: detached threads may outlive main
	return *s;
}

thread_local Tcb* t_current = nullptr;

using Lock = std::unique_lock<std::mutex>;

// --- clocks ----------------------------------------------------------------------------

std::uint64_t wall_ns() {
	return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
	    .count();
}

// The calling thread's own clock, which stops while other threads have its processor: cycles of
// a fixed length on Windows, nanoseconds elsewhere.
std::uint64_t thread_clock() {
#ifdef _WIN32
	ULONG64 cycles = 0;
	QueryThreadCycleTime(GetCurrentThread(), &cycles);
	return cycles;
#else
	timespec ts{};
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
	return std::uint64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec;
#endif
}

template <std::size_t N>
double median(std::array<double, N>& of) {
	std::nth_element(of.begin(), of.begin() + N / 2, of.end());
	return of[N / 2];
}

// Windows doesn't say how long a cycle is, so it's timed against the wall clock. That one goes on
// while another program has the processor, which over a single stretch could make a cycle many
// times too long. So it's timed over many short ones. Those that are cut into can only be too
// long: one of the shortest is right (not the very shortest, for the odd misreading).
double time_cycles() {
#ifdef _WIN32
	std::array<double, 41> found;
	for (double& one : found) {
		const auto wall = wall_ns();
		const auto cycles = thread_clock();
		std::uint64_t took;
		while ((took = wall_ns() - wall) < 100000) {
		}
		one = double(took) / double(thread_clock() - cycles);
	}
	std::sort(found.begin(), found.end());
	return found[4];
#else
	return 1.0;
#endif
}

// The time of the last tick, which delays and timeouts count whole ticks from, as FreeRTOS's do.
std::uint64_t last_tick() { return S().now_us / TICK_US * TICK_US; }

// --- slices ----------------------------------------------------------------------------

// Hand the baton back to the host and sleep until it is handed to us again.
// A task deleted while parked is never handed the baton again.
void park(Lock& lk) {
	Tcb* self = t_current;
	S().running = nullptr;
	S().host_cv.notify_one();
	self->cv.wait(lk, [self] { return S().running == self; });
}

void start_clock(Tcb* t) {
	t->overhead += S().read_ns;  // (the clock is read again when it stops)
	t->clock = thread_clock();
}

std::uint64_t last_mark(const Tcb* t) { return t->marks.empty() ? 0 : t->marks.back().spent; }

// The CPU time the slice under way has taken (ns): never less than at its last mark, though what
// measuring took is only known on average.
std::uint64_t spent_ns(const Tcb* t) {
	if (S().replay) return (t->charged - t->remaining) * 1000;
	const auto ran = t->ran + (t == t_current ? thread_clock() - t->clock : 0);
	const auto spent = std::max(0.0, ran * S().cycle_ns - t->overhead);
	return std::max(static_cast<std::uint64_t>(spent), last_mark(t));
}

// A name for CPU reports: always UTF-8, whatever the source was saved as, and on one line.
std::string report_name(const Tcb* t) {
	const std::string& text = t->label.empty() ? t->name : t->label;
	std::string out;
	for (std::size_t k = 0; k < text.size();) {
		const auto c = static_cast<unsigned char>(text[k]);
		const std::size_t n = c < 0x80 ? 1 : c >> 5 == 6 ? 2 : c >> 4 == 14 ? 3 : c >> 3 == 30 ? 4 : 0;
		std::size_t whole = 1;
		while (whole < n && k + whole < text.size() && (text[k + whole] & 0xC0) == 0x80) ++whole;
		if (n && whole == n) {
			out += c < 32 ? std::string(" ") : text.substr(k, n);
		} else if (k + whole < text.size()) {
			out += '?';  // (a character cut in two at the end is left out)
		}
		k += whole;
	}
	while (!out.empty() && out.back() == ' ') out.pop_back();
	return out;
}

// Gives a task the costs of the recorded one of its name: the first that no other task has, or
// the last, where this run has more tasks of the name than the recording.
void match(Tcb* t) {
	if (t->recorded) t->recorded->taken = false;
	t->recorded = nullptr;
	const std::string name = report_name(t);
	for (Recorded& one : S().recorded) {
		if (one.name != name || one.slices.empty()) continue;
		t->recorded = &one;
		if (!one.taken) break;
	}
	if (t->recorded) t->recorded->taken = true;
}

// The cost of the slice under way: the recorded slice in its place, or past the end of the
// recording its last (the simulator puts a typical one there: bridge/cpu.py's charge).
void find_cost(Tcb* t) {
	t->mark = 0;
	t->cost = nullptr;
	if (!t->recorded) return;
	const auto& slices = t->recorded->slices;
	t->cost = &slices[std::min(t->slices.size(), slices.size() - 1)];
}

void begin_slice(Tcb* t) {
	if (!S().measure && !S().replay) return;
	t->slice = Slice{};
	t->slice.at = t->ready_us;
	t->working = true;
	t->points = {};
	if (S().replay) {
		for (; S().matched < S().tasks.size(); ++S().matched) match(S().tasks[S().matched]);
		t->charged = 0;
		find_cost(t);
		return;
	}
	t->ran = 0;
	t->overhead = 0;
	t->marks.clear();
	t->checked = wall_ns();
	start_clock(t);
}

void end_slice(Tcb* t) {
	if (!t->working) return;
	t->slice.spent = spent_ns(t);
	t->slice.end = S().now_us;
	t->slice.marks = t->marks;
	t->slices.push_back(std::move(t->slice));
	t->working = false;
}

// The calling task waits: its slice ends, and the next begins once it has what it waits for.
void wait(Lock& lk) {
	Tcb* self = t_current;
	end_slice(self);
	park(lk);
	self->spin = 0;
	begin_slice(self);
}

// It might have had to wait, and didn't: its slice ends all the same, so that the slices of a
// replay are those of the recording. The next one could begin at `since`.
void next_slice(std::uint64_t since) {
	Tcb* self = t_current;
	self->ready_us = std::max(since, self->slice.at);
	end_slice(self);
	begin_slice(self);
}

// The slice ends where a wait begins that may be over at once, or take several goes:
// begin_slice() after it.
void leave_slice() {
	end_slice(t_current);
	t_current->ready_us = S().now_us;
}

// It has given up the processor, or waits for a mutex, and goes on with the same slice after that.
void give_way(Lock& lk) {
	Tcb* self = t_current;
	if (S().measure) self->ran += thread_clock() - self->clock;
	park(lk);
	self->spin = 0;
	if (S().measure) start_clock(self);
}

// A replay: the simulated processor has this much work to do before the task's code goes on.
void spend(Lock& lk, std::uint64_t us) {
	Tcb* self = t_current;
	if (us == 0 || S().over) return;
	self->charged += us;
	self->remaining = us;
	self->state = TaskState::ready;
	park(lk);
}

// The rest of the slice's recorded cost, as it ends.
void spend_rest(Lock& lk) {
	Tcb* self = t_current;
	if (S().replay && self == S().competition && self->slices.empty()) {
		host_emit("BEGAN " + std::to_string(S().competition_serial));
	}
	if (self->cost && self->cost->spent > self->charged) spend(lk, self->cost->spent - self->charged);
}

// The calling task makes a PROS call: a measured slice may get a mark, and a replayed one takes the
// time it had taken by then. The PROS functions that read or drive the robot, tell the time, or
// have to do with other tasks begin with this.
//
// A replay may go another way than its recording: read a sensor once more, say. If that moved every
// call after it by one, work done before a mutex was taken could come to be done while the task has
// it, and keep out all that want it. So a mutex's calls are counted for themselves.
void point(Call kind = Call::other) {
	Tcb* self = t_current;
	if (!self || !self->working) return;
	const auto k = static_cast<std::uint32_t>(kind);
	const std::uint32_t call = ++self->points[k] + k * CALL_KIND;
	if (S().replay) {
		if (!self->cost) return;
		std::uint64_t by = 0;
		const auto& marks = self->cost->marks;
		for (auto next = self->mark; next < marks.size(); ++next) {
			if (marks[next].call / CALL_KIND != k || marks[next].call > call) continue;
			by = marks[next].spent;
			self->mark = next + 1;
		}
		if (by > self->charged) {
			Lock lk(S().m);
			spend(lk, by - self->charged);
		}
		return;
	}
	self->overhead += S().point_ns;
	const auto now = wall_ns();
	if (now - self->checked < MARK_NS) return;
	self->checked = now;
	const auto spent = spent_ns(self);
	self->overhead += S().mark_ns;
	if (spent >= last_mark(self) + MARK_NS) self->marks.push_back({call, spent});
}

// What measuring takes, of a task that does nothing else, to leave out of what others do.
void time_measuring() {
	Tcb probe;
	t_current = &probe;
	begin_slice(&probe);
	std::array<double, 101> found;
	const auto time = [&found](int points, double known, auto prepare) {
		for (double& one : found) {
			prepare();
			const auto start = thread_clock();
			for (int k = 0; k < points; ++k) point();
			one = (double(thread_clock() - start) * S().cycle_ns - known) / std::max(points, 1);
		}
		return std::max(0.0, median(found));
	};
	S().read_ns = time(0, 0, [] {});
	S().point_ns = time(32, S().read_ns, [&probe] { probe.checked = wall_ns(); });  // (too soon for a mark)
	S().mark_ns = time(1, S().read_ns + S().point_ns, [&probe] { probe.checked = 0; });
	t_current = nullptr;
}

// The tasks the route runner follows: those a task creates while it holds `mutex` (LemLib
// starts each async motion's task holding its chassis' motion mutex). Its callbacks run in
// the task that creates one, and in the one that ends (or the task deleting it).
struct Follow {
	SimMutex* mutex = nullptr;
	void (*started)(std::uint32_t) = nullptr;
	void (*ended)(std::uint32_t) = nullptr;
	std::uint32_t count = 0;
};

Follow& F() {
	static Follow f;
	return f;
}

// Owner of a mutex taken outside any task (from a global constructor).
Tcb g_no_task;

// --- tasks -----------------------------------------------------------------------------

void list(Tcb* t) {
	if (!S().replay || t->listed) return;
	S().ready[t->priority].add(t);
	t->listed = true;
}

void unlist(Tcb* t) {
	if (!t->listed) return;
	S().ready[t->priority].remove(t);
	t->listed = false;
}

void make_ready(Tcb* t) {
	t->state = TaskState::ready;
	t->wait = Wait::none;
	t->wake_us = NEVER;
	t->ready_us = S().now_us;
	t->seq = ++S().seq;
	list(t);
}

// The next task to have the processor. In a replay that's the one that has it, until it waits or
// `yields`.
Tcb* pick_ready() {
	if (S().replay) {
		if (S().current && S().current->listed && !S().yields) return S().current;
		S().current = nullptr;
		S().yields = false;
		for (auto of = S().ready.rbegin(); of != S().ready.rend(); ++of) {
			if (of->size()) return S().current = of->next();
		}
		return nullptr;
	}
	Tcb* best = nullptr;
	for (Tcb* t : S().tasks) {
		if (t->state != TaskState::ready) continue;
		if (!best || t->priority > best->priority || (t->priority == best->priority && t->seq < best->seq)) best = t;
	}
	return best;
}

void block(Tcb* self, Wait wait, std::uint64_t wake_us) {
	unlist(self);
	self->state = TaskState::blocked;
	self->wait = wait;
	self->wake_us = wake_us;
	self->timed_out = false;
	self->seq = ++S().seq;
}

std::uint64_t timeout_to_wake(std::uint32_t timeout_ms) {
	return timeout_ms == TIMEOUT_MAX ? NEVER : last_tick() + std::uint64_t(timeout_ms) * TICK_US;
}

void remove_waiter(Tcb* t) {
	if (t->waiting_on) {
		auto& w = t->waiting_on->waiters;
		w.erase(std::remove(w.begin(), w.end(), t), w.end());
		t->waiting_on = nullptr;
	}
}

// Whether a task of a higher priority is ready.
bool outranked(const Tcb* t) {
	return std::any_of(S().tasks.begin(), S().tasks.end(), [t](const Tcb* other) {
		return other->state == TaskState::ready && other->priority > t->priority;
	});
}

// The calling task lets the others go first.
void yield(Lock& lk) {
	make_ready(t_current);
	S().yields = true;
	give_way(lk);
}

// FreeRTOS switches as soon as a higher-priority task becomes ready, as `woken` may have been. For
// one that is resumed, so it does if that's an `equal`.
void let_in(Lock& lk, const Tcb* woken, bool equal = false) {
	const Tcb* self = t_current;
	if (!self) return;
	const bool first = equal && woken->priority == self->priority;
	if (first || (S().replay ? woken->priority > self->priority : outranked(self))) yield(lk);
}

void change_priority(Tcb* t, std::uint32_t priority) {
	const bool listed = t->listed;
	unlist(t);
	t->priority = priority;
	if (listed) list(t);  // the last of those that have it
}

// A replay follows FreeRTOS in this too: a task that holds a mutex runs at the priority of the
// highest one waiting for it, or a task between the two could hold both up. (Where nothing takes
// time, nothing can: it would only change the order of tasks within a millisecond.) Whether it has
// anything from this one, to take back if the wait comes to nothing.
bool inherit(Tcb* owner, std::uint32_t priority) {
	if (!S().replay) return false;
	const bool raised = owner->priority < priority;
	if (raised) change_priority(owner, priority);
	return raised || owner->own_priority < priority;
}

// Back to its own priority, or that of a task that still waits (`least`). It keeps what it has
// inherited until it has given back every mutex it holds, whichever that was for.
bool disinherit(Tcb* owner, std::uint32_t least) {
	const auto priority = std::max(least, owner->own_priority);
	if (!S().replay || owner->priority == priority) return false;
	change_priority(owner, priority);
	return true;
}

// The calling task waits for a mutex until then. Whether it has it now.
bool take(Lock& lk, SimMutex* m, std::uint64_t until) {
	Tcb* self = t_current ? t_current : &g_no_task;  // (which never waits)
	bool inherited = false;
	while (m->owner && until > last_tick()) {
		inherited = inherit(m->owner, self->priority);
		block(self, Wait::mutex, until);
		self->waiting_on = m;
		auto pos = std::find_if(m->waiters.begin(), m->waiters.end(),
		                        [self](Tcb* w) { return w->priority < self->priority; });
		m->waiters.insert(pos, self);
		give_way(lk);
		if (!S().replay && !self->timed_out) return true;  // the giver handed us ownership
		// In a replay the mutex was only free as this one woke: another may have been quicker. In
		// either, it may have been suspended and resumed, which ends no wait for a mutex
	}
	self->timed_out = false;
	if (!m->owner) {
		m->owner = self;
		m->count = 1;
		++self->mutexes;
		return true;
	}
	// Its holder needs this task's priority no more, only that of any that still waits
	if (inherited && m->owner->mutexes == 1) {
		disinherit(m->owner, m->waiters.empty() ? 0 : m->waiters.front()->priority);
	}
	return false;
}

void give(Lock& lk, SimMutex* m) {
	Tcb* owner = m->owner;
	if (owner->mutexes) --owner->mutexes;
	const bool lowered = !owner->mutexes && disinherit(owner, 0);
	Tcb* next = m->waiters.empty() ? nullptr : m->waiters.front();
	// A replay's is free until `next` runs, as on a Brain. Else it's that one's already: where
	// nothing takes time, a loop that gives it and takes it again would never let it in.
	m->owner = S().replay ? nullptr : next;
	m->count = m->owner ? 1 : 0;
	if (!next) {
		if (lowered && t_current) yield(lk);
		return;
	}
	if (m->owner) ++next->mutexes;
	m->waiters.erase(m->waiters.begin());
	next->waiting_on = nullptr;
	make_ready(next);
	let_in(lk, next);
}

// It has been notified: if that's what it waits for, it goes on.
void notified(Lock& lk, Tcb* t) {
	t->notify_pending = true;
	// (One whose time is over still waits for it until it runs, and goes behind its equals again)
	const bool still = S().replay && t->state == TaskState::ready;
	if (t->wait == Wait::notify && (t->state == TaskState::blocked || still)) {
		unlist(t);
		make_ready(t);
		let_in(lk, t);
	}
}

// The calling task waits for a notification until then, if it has none: how many it had.
std::uint32_t take_notifications(Lock& lk, bool clear, std::uint64_t until) {
	Tcb* self = t_current;
	if (self->notify_value == 0 && until > last_tick()) {
		block(self, Wait::notify, until);
		park(lk);
		self->spin = 0;
		self->wait = Wait::none;
	}
	const std::uint32_t value = self->notify_value;
	if (value) self->notify_value = clear ? 0 : value - 1;
	self->notify_pending = false;
	return value;
}

// PROS's kernel has no limit to such a wait, and keeps the task with those that are suspended
// (tasks.c: prvAddCurrentTaskToDelayedList). So it reads as one, and resume() ends the wait.
bool counts_as_suspended(const Tcb* t) {
	return t->state == TaskState::suspended ||
	       (t->state == TaskState::blocked && t->wait == Wait::notify && t->wake_us == NEVER);
}

// A task that is about to end notifies those that join it, the last to have come first. It's still
// there meanwhile: one of a higher priority goes on at once, and sees that.
void notify_joiners(Lock& lk, Tcb* t) {
	auto& left = S().to_notify;
	const auto notify = [&] {
		while (!left.empty()) {
			Tcb* joiner = left.front();
			left.erase(left.begin());
			++joiner->notify_value;
			notified(lk, joiner);
		}
	};
	if (t_current) {
		take(lk, &S().joins, NEVER);
	} else {
		// PROS's daemon, whose priority is above the program's: a task that has the mutex gets it
		// from this one, and is done with it first
		notify();
		if (S().joins.owner == t) give(lk, &S().joins);
	}
	left.swap(t->joiners);
	notify();
	if (t_current) give(lk, &S().joins);
}

void mark_deleted(Tcb* t) {
	end_slice(t);  // (cut short, if it was in the middle of one)
	remove_waiter(t);
	unlist(t);
	t->state = TaskState::deleted;
	t->wait = Wait::none;
}

// A followed task's end, said once; called without the scheduler's lock (the callback prints).
void report_end(Tcb* t) {
	if (!t->followed || t->follow_ended) return;
	t->follow_ended = true;
	if (F().ended) F().ended(t->follow_serial);
}

// The calling task's function has returned, once its last slice is done.
void task_returned() {
	if (!S().replay) return;
	Lock lk(S().m);
	spend_rest(lk);
}

void thread_main(Tcb* t) {
	{
		Lock lk(S().m);
		t->cv.wait(lk, [t] { return S().running == t; });
	}
	t_current = t;
	begin_slice(t);
	// Caught here, not left to std::terminate: on Windows an exception that leaves the
	// thread reaches the OS crash filter first, without its message.
	try {
		t->fn(t->arg);
		task_returned();
		report_end(t);
	} catch (const std::exception& e) {
		host_uncaught_exception(e.what());
	} catch (...) {
		host_uncaught_exception(nullptr);
	}
	end_slice(t);
	Lock lk(S().m);
	notify_joiners(lk, t);
	mark_deleted(t);
	S().running = nullptr;
	S().host_cv.notify_one();
}

// `origin`: the function that creates it, which it goes by without a name
Tcb* spawn(void (*fn)(void*), void* arg, std::uint32_t prio, const char* name, const std::string& origin = "") {
	Tcb* t = new Tcb();
	t->id = S().next_id++;
	t->priority = t->own_priority = std::clamp<std::uint32_t>(prio, TASK_PRIORITY_MIN, HIGHEST_PRIORITY);
	t->name = name ? std::string(name).substr(0, TASK_NAME_MAX_LEN) : "";
	t->label = origin;
	t->fn = fn;
	t->arg = arg;
	if (F().mutex && t_current && F().mutex->owner == t_current) {
		t->followed = true;
		t->follow_serial = F().count++;
	}
	make_ready(t);
	S().tasks.push_back(t);
	std::thread(thread_main, t).detach();
	return t;
}

Tcb* resolve(pros::task_t task) {
	return task ? static_cast<Tcb*>(task) : t_current;
}

// Whether the caller is a task, which can wait; says so if it isn't.
bool can_wait() {
	if (t_current) return true;
	host_warn_once("delay-outside-task",
	               "pros::delay was called outside a PROS task (from a global constructor or a "
	               "std::thread); it returns immediately in the simulator");
	return false;
}

void sleep_until(Lock& lk, std::uint64_t wake_us) {
	block(t_current, Wait::delay, wake_us);
	wait(lk);
}

// The calling task has made so many PROS calls without a wait that it's in a loop until some time
// comes. On a Brain it would, so a millisecond goes by.
void stay_busy(Lock& lk) {
	Tcb* self = t_current;
	if (S().replay && !S().over) {
		// It has the processor all this time, for a tick at least, and it's still its turn
		spend_rest(lk);
		if (self->charged < TICK_US) spend(lk, TICK_US - self->charged);
		self->spin = 0;
		next_slice(S().now_us);
		return;
	}
	sleep_until(lk, S().now_us + TICK_US);
}

// The calling task lets its equals go first, with nothing to wait for. A loop of that is one of
// the above, too.
void give_turn(Lock& lk) {
	Tcb* self = t_current;
	if (self->turns_us != S().now_us) self->turns = 0;
	self->turns_us = S().now_us;
	if (S().spin_limit == 0 || ++self->turns < S().spin_limit) {
		yield(lk);
	} else {
		self->turns = 0;
		stay_busy(lk);
	}
}

struct CompetitionArg {
	void (*fn)();
	std::uint32_t serial;
};

void competition_entry(void* p) {
	auto* arg = static_cast<CompetitionArg*>(p);
	arg->fn();
	task_returned();
	host_emit("F " + std::to_string(arg->serial));
	delete arg;
}

}  // namespace

void cpu_init(bool charge) {
	host_emit("CPU 3");  // which protocol this is: the simulator refuses a program with another
	S().replay = charge;
	S().measure = !charge;
	if (charge) {  // a replay never looks at a real clock
		for (Tcb* t : S().tasks) list(t);  // (those that global constructors made)
		return;
	}
	S().cycle_ns = time_cycles();
	time_measuring();
	// Several short goes at each kernel, for one of them to find the PC with time for it
	vexsim_cpu::Kernels kernels;
	const auto clock = [] { return thread_clock() * S().cycle_ns / 1000; };
	for (int go = 0; go < 5; ++go) {
		for (int k = 0; k < vexsim_cpu::count; ++k) {
			const double us = kernels.time(k, 1300, clock);
			S().kernels[k] = go ? std::min(S().kernels[k], us) : us;
		}
	}
}

void cpu_task(const char* name) {
	S().recorded.emplace_back();
	S().recorded.back().name = name;
}

// "TOTAL[,CALL,SPENT]...", us, with a mark for each CALL
void cpu_costs(const char* slices) {
	if (S().recorded.empty()) return;
	while (true) {
		char* end;
		Slice slice;
		slice.spent = std::strtoull(slices, &end, 10);
		if (end == slices) return;
		while (*end == ',') {
			Mark mark;
			mark.call = std::strtoul(end + 1, &end, 10);
			if (*end == ',') mark.spent = std::strtoull(end + 1, &end, 10);
			slice.marks.push_back(mark);
		}
		S().recorded.back().slices.push_back(std::move(slice));
		slices = end;
	}
}

// "K kernel us" lines; then a task's "T id priority flags name" (1: a task of a higher priority
// interrupted it, 2: the recording has no costs for it) and its slices, "at end ns calls
// [call:ns]..."
std::string cpu_profile() {
	std::ostringstream out;
	if (S().measure) {
		for (int k = 0; k < vexsim_cpu::count; ++k) out << "K " << vexsim_cpu::keys[k] << ' ' << S().kernels[k] << '\n';
	}
	const auto put = [&out](const Slice& slice) {
		out << slice.at << ' ' << slice.end << ' ' << slice.spent << ' ' << slice.calls;
		for (const Mark& mark : slice.marks) out << ' ' << mark.call << ':' << mark.spent;
		out << '\n';
	};
	for (Tcb* t : S().tasks) {
		if (t->slices.empty() && !t->working) continue;
		const int flags = (t->interrupted ? 1 : 0) | (S().replay && !t->recorded ? 2 : 0);
		out << "T " << t->id << ' ' << t->own_priority << ' ' << flags << ' ' << report_name(t) << '\n';
		for (const Slice& slice : t->slices) put(slice);
		// It may be in the middle of one (a replay's work, or a wait for a mutex)
		if (t->working) put({t->slice.at, S().now_us, spent_ns(t), t->slice.calls, t->marks});
	}
	return out.str();
}

// A display label is separate from the name returned by task_get_name().
extern "C" void vexsim_name_task(const char* label) {
	Tcb* self = t_current;
	if (!self || !label || self->label == label) return;
	self->label = std::string(label).substr(0, 96);
	if (!S().replay || !self->working) return;
	match(self);
	find_cost(self);
	// What it had by its old name may be another's: those that haven't begun look again, in order
	std::vector<Tcb*> others;
	for (std::size_t k = 0; k < S().matched; ++k) {
		Tcb* t = S().tasks[k];
		if (t->working || !t->slices.empty()) continue;
		if (t->recorded) t->recorded->taken = false;
		t->recorded = nullptr;
		others.push_back(t);
	}
	for (Tcb* t : others) match(t);
}

// The next task is created for a function with this signature, and has no name to go by. GCC puts
// the function that creates it there, for a lambda ("<lambda()>" for one made outside any).
extern "C" void vexsim_task_origin(const char* signature) {
	const std::string text(signature);
	const auto at = text.find("F = ");
	S().origin.clear();
	if (at == std::string::npos || text[at + 4] == '<') return;
	S().origin = text.substr(at + 4, text.find('(', at + 4) - at - 4).substr(0, 96);
}

void sched_configure(std::uint32_t spin_calls_per_ms, std::uint32_t busy_timeout_ms) {
	S().spin_limit = spin_calls_per_ms;
	S().busy_timeout_ms = busy_timeout_ms;
}

bool sched_replays() { return S().replay; }

std::uint64_t sched_now_us() { return S().now_us; }

Tcb* current_task() { return t_current; }

namespace {

// The highest priority of the tasks it wakes.
std::uint32_t wake_due() {
	// Wake due tasks in the order their wake times came up; those of one tick as they were created,
	// or in a replay as they began to wait, which is FreeRTOS's order.
	std::vector<Tcb*> due;
	std::uint32_t highest = 0;
	for (Tcb* t : S().tasks) {
		if (t->state == TaskState::blocked && t->wake_us <= S().now_us) due.push_back(t);
	}
	std::stable_sort(due.begin(), due.end(), [](Tcb* a, Tcb* b) {
		return a->wake_us != b->wake_us ? a->wake_us < b->wake_us : S().replay && a->seq < b->seq;
	});
	for (Tcb* t : due) {
		const auto wait = t->wait;
		if (wait != Wait::delay) t->timed_out = true;
		remove_waiter(t);
		make_ready(t);
		if (wait == Wait::notify) t->wait = wait;  // (until it runs: task_notify_ext)
		highest = std::max(highest, t->priority);
	}
	return highest;
}

std::uint64_t next_wake() {
	std::uint64_t next = NEVER;
	for (Tcb* t : S().tasks) {
		if (t->state == TaskState::blocked) next = std::min(next, t->wake_us);
	}
	return next;
}

std::uint64_t next_tick() { return last_tick() + TICK_US; }

// The simulated processor works on `t` until that work is done, a tick, or the horizon.
void work_on(Tcb* t) {
	const auto until = std::min({S().now_us + t->remaining, next_tick(), S().horizon});
	t->remaining -= until - S().now_us;
	S().now_us = until;
	if (until % TICK_US) return;
	// Its turn is over with the tick, for one of a higher priority that wakes or an equal
	const auto woken = wake_due();
	if (woken > t->priority || S().ready[t->priority].size() > 1) S().yields = true;
	if (woken > t->priority && t->remaining) t->interrupted = true;
}

void run_task(Lock& lk, Tcb* t) {
	t->state = TaskState::running;
	S().running = t;
	t->cv.notify_one();
	auto start = std::chrono::steady_clock::now();
	while (S().running != nullptr) {
		S().host_cv.wait_for(lk, std::chrono::milliseconds(20));
		if (S().running == nullptr) break;
		host_drain_console();  // a chatty task can fill the console pipe
		double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
		if (S().busy_timeout_ms && seconds * 1000.0 > S().busy_timeout_ms) host_busy(S().running, seconds);
	}
	host_drain_console();
}

}  // namespace

void sched_wake(std::uint64_t now_us) {
	Lock lk(S().m);
	if (S().replay) {
		// The processor gets there first: work, and code that goes on after it, before `now_us`
		S().horizon = std::max(S().horizon, now_us);
		while (S().now_us < S().horizon) {
			Tcb* t = pick_ready();
			if (!t) {
				S().now_us = std::max(S().now_us, std::min(S().horizon, next_wake()));
				wake_due();
			} else if (t->remaining) {
				work_on(t);
			} else {
				run_task(lk, t);
			}
		}
	}
	S().now_us = std::max(S().now_us, now_us);
	wake_due();
}

std::uint64_t sched_run() {
	Lock lk(S().m);
	while (Tcb* t = pick_ready()) {
		if (t->remaining) return std::min(S().now_us + t->remaining, next_tick());
		run_task(lk, t);
	}
	return next_wake();
}

void sched_stop() {
	if (!S().replay) return;
	Lock lk(S().m);
	S().over = true;
	// What was ready goes on to its next wait. It may be a log's saver, or have a mutex that needs.
	for (Tcb* t : S().tasks) t->remaining = 0;
}

void sched_start_competition_task(void (*fn)(), const char* task_name, std::uint32_t serial) {
	Lock lk(S().m);
	Tcb* last = S().competition;
	if (last && last->state != TaskState::deleted) {
		notify_joiners(lk, last);
		mark_deleted(last);
	}
	S().competition = spawn(competition_entry, new CompetitionArg{fn, serial}, TASK_PRIORITY_DEFAULT, task_name);
	S().competition_serial = serial;
	// PROS puts it in the last one's place in memory. If that one was still in a join(), its kernel
	// doesn't forget (task_notify_when_deleting.c's unsubscribe_hook_cb looks for the wrong thing):
	// this one gets the notification
	for (Tcb* t : S().tasks) std::replace(t->joiners.begin(), t->joiners.end(), last, S().competition);
	S().yields = true;  // (PROS's daemon does this, above whatever was at work)
}

void api_call() {
	Tcb* self = t_current;
	point();
	if (!self) return;
	++self->slice.calls;
	if (S().spin_limit == 0 || ++self->spin < S().spin_limit) return;
	Lock lk(S().m);
	stay_busy(lk);
}

}  // namespace vexsim

using namespace vexsim;

extern "C" {
namespace pros {
namespace c {

uint32_t millis(void) {
	api_call();
	return static_cast<uint32_t>(S().now_us / 1000);
}

uint64_t micros(void) {
	api_call();
	return S().now_us;
}

task_t task_create(task_fn_t function, void* const parameters, uint32_t prio, const uint16_t stack_depth,
                   const char* const name) {
	(void)stack_depth;
	std::string origin;
	origin.swap(S().origin);  // (before another task creates one)
	point();
	Lock lk(S().m);
	Tcb* t = spawn(function, parameters, prio, name, origin);
	if (t->followed && F().started) {
		lk.unlock();
		F().started(t->follow_serial);
		lk.lock();
	}
	let_in(lk, t);
	return t;
}

void task_delete(task_t task) {
	Tcb* t = resolve(task);
	if (!t) return;
	point();
	if (t == t_current) task_returned();
	if (t_current && t->state != TaskState::deleted) report_end(t);
	Lock lk(S().m);
	if (t->state == TaskState::deleted) return;
	if (t == t_current) end_slice(t);
	notify_joiners(lk, t);
	if (t->state == TaskState::deleted) return;  // (one of them did it)
	mark_deleted(t);
	if (t == t_current) {
		S().running = nullptr;
		S().host_cv.notify_one();
		t->cv.wait(lk, [] { return false; });  // a deleted task never runs again
	}
}

void task_delay(const uint32_t milliseconds) {
	if (!can_wait()) return;
	point();
	Lock lk(S().m);
	if (milliseconds == 0) {
		give_turn(lk);
		return;
	}
	spend_rest(lk);
	sleep_until(lk, last_tick() + std::uint64_t(milliseconds) * TICK_US);
}

void delay(const uint32_t milliseconds) { task_delay(milliseconds); }

void task_delay_until(uint32_t* const prev_time, const uint32_t delta) {
	const std::uint64_t since_us = std::uint64_t(*prev_time) * TICK_US;
	uint32_t wake_ms = *prev_time + delta;
	*prev_time = wake_ms;
	point();
	if (t_current) {
		Lock lk(S().m);
		spend_rest(lk);
		// (Since a time to come, FreeRTOS doesn't wait: it takes its clock to have gone round)
		if (std::uint64_t(wake_ms) * TICK_US > S().now_us && !(S().replay && since_us > S().now_us)) {
			sleep_until(lk, std::uint64_t(wake_ms) * TICK_US);
			return;
		}
		// Already late: FreeRTOS lets its equals in, but doesn't block. In a replay it's late for
		// the work it goes on with (measured, all of that is at the same moment).
		next_slice(S().replay ? std::uint64_t(wake_ms) * TICK_US : S().now_us);
		if (S().replay) give_turn(lk);
	} else if (std::uint64_t(wake_ms) * TICK_US > S().now_us) {
		can_wait();  // (it can't)
		return;
	}
	api_call();
}

uint32_t task_get_priority(task_t task) {
	Tcb* t = resolve(task);
	return t ? t->priority : 0;
}

void task_set_priority(task_t task, uint32_t prio) {
	Tcb* t = resolve(task);
	if (!t) return;
	if (prio > HIGHEST_PRIORITY) {  // (its assert is an endless loop, with interrupts off)
		host_warn_once("priority-too-high", "task_set_priority() with a priority over 15 (TASK_PRIORITY_MAX is 16) "
		                                    "stops the whole program on a Brain: PROS's kernel has 0 to 15");
	}
	point();
	Lock lk(S().m);
	const auto was = t->own_priority;
	const bool inherited = t->priority != was;
	t->own_priority = std::clamp<std::uint32_t>(prio, TASK_PRIORITY_MIN, HIGHEST_PRIORITY);
	if (t->own_priority != was) change_priority(t, inherited ? t->priority : t->own_priority);
	if (!S().replay) {
		let_in(lk, t);
	} else if (t_current && t->state != TaskState::deleted) {
		// The others get a turn if this task's is lower now, or that one's went up to its own at least
		const bool lower = t->own_priority < was, higher = t->own_priority > was;
		if (t == t_current ? lower : higher && t->own_priority >= t_current->priority) yield(lk);
	}
}

task_state_e_t task_get_state(task_t task) {
	Tcb* t = resolve(task);
	if (!t) return E_TASK_STATE_INVALID;
	if (t == t_current) return E_TASK_STATE_RUNNING;
	if (counts_as_suspended(t)) return E_TASK_STATE_SUSPENDED;
	switch (t->state) {
		case TaskState::ready:
		case TaskState::running:
			return E_TASK_STATE_READY;
		case TaskState::blocked:
			return E_TASK_STATE_BLOCKED;
		case TaskState::suspended:
			return E_TASK_STATE_SUSPENDED;
		case TaskState::deleted:
			return E_TASK_STATE_DELETED;
	}
	return E_TASK_STATE_INVALID;
}

void task_suspend(task_t task) {
	Tcb* t = resolve(task);
	if (!t) return;
	point();
	Lock lk(S().m);
	if (t->state == TaskState::deleted) return;
	if (t == t_current) spend_rest(lk);
	remove_waiter(t);
	unlist(t);
	t->state = TaskState::suspended;
	if (t == t_current) wait(lk);
}

void task_resume(task_t task) {
	Tcb* t = resolve(task);
	if (!t) return;
	point();
	Lock lk(S().m);
	if (!counts_as_suspended(t)) return;
	const bool waits = t->state == TaskState::blocked;
	if (t->wait == Wait::mutex) t->timed_out = true;
	make_ready(t);
	if (waits) t->wait = Wait::notify;  // (until it runs: task_notify_ext)
	let_in(lk, t, true);
}

uint32_t task_get_count(void) {
	Lock lk(S().m);
	return static_cast<uint32_t>(std::count_if(S().tasks.begin(), S().tasks.end(),
	                                           [](Tcb* t) { return t->state != TaskState::deleted; }));
}

char* task_get_name(task_t task) {
	Tcb* t = resolve(task);
	return t ? const_cast<char*>(t->name.c_str()) : nullptr;
}

task_t task_get_by_name(const char* name) {
	Lock lk(S().m);
	for (Tcb* t : S().tasks) {
		if (t->state != TaskState::deleted && t->name == name) return t;
	}
	return nullptr;
}

task_t task_get_current() { return t_current; }

uint32_t task_notify_ext(task_t task, uint32_t value, notify_action_e_t action, uint32_t* prev_value) {
	Tcb* t = resolve(task);
	if (!t) return 0;
	point();
	Lock lk(S().m);
	if (prev_value) *prev_value = t->notify_value;
	switch (action) {
		case E_NOTIFY_ACTION_NONE:
			break;
		case E_NOTIFY_ACTION_BITS:
			t->notify_value |= value;
			break;
		case E_NOTIFY_ACTION_INCR:
			t->notify_value++;
			break;
		case E_NOTIFY_ACTION_OWRITE:
			t->notify_value = value;
			break;
		case E_NOTIFY_ACTION_NO_OWRITE:
			if (t->notify_pending) return 0;
			t->notify_value = value;
			break;
	}
	notified(lk, t);
	return 1;
}

uint32_t task_notify(task_t task) { return task_notify_ext(task, 0, E_NOTIFY_ACTION_INCR, nullptr); }

uint32_t task_notify_take(bool clear_on_exit, uint32_t timeout) {
	Tcb* self = t_current;
	if (!self) return 0;
	point();
	Lock lk(S().m);
	if (timeout == 0) return take_notifications(lk, clear_on_exit, last_tick());
	spend_rest(lk);
	leave_slice();
	const auto value = take_notifications(lk, clear_on_exit, timeout_to_wake(timeout));
	begin_slice(self);
	return value;
}

bool task_notify_clear(task_t task) {
	Tcb* t = resolve(task);
	if (!t) return false;
	Lock lk(S().m);
	bool was = t->notify_pending;
	t->notify_pending = false;
	return was;
}

void task_join(task_t task) {
	Tcb* t = static_cast<Tcb*>(task);
	Tcb* self = t_current;
	if (!t || !self) return;
	point();
	Lock lk(S().m);
	spend_rest(lk);
	leave_slice();
	if (t != self && t->state != TaskState::deleted) {
		take(lk, &S().joins, NEVER);
		auto& all = t->joiners;
		if (std::find(all.begin(), all.end(), self) == all.end()) all.insert(all.begin(), self);
		give(lk, &S().joins);
	}
	// PROS looks at the task, waits up to 20 ms for a notification, and only then goes by what it
	// saw. So one that has ended already, which notifies no more, takes that long, and any
	// notification ends a join(), whoever it's from
	bool ended;
	do {
		ended = t->state == TaskState::deleted;
	} while (!take_notifications(lk, true, last_tick() + 20 * TICK_US) && !ended);
	begin_slice(self);
}

mutex_t mutex_create(void) {
	return new SimMutex();
}

mutex_t mutex_recursive_create(void) {
	auto* m = new SimMutex();
	m->recursive = true;
	return m;
}

void mutex_delete(mutex_t mutex) {
	(void)mutex;  // tasks may still be waiting on it; leak it like a deleted task
}

bool mutex_take(mutex_t mutex, uint32_t timeout) {
	auto* m = static_cast<SimMutex*>(mutex);
	if (!m) {
		errno = EINVAL;
		return false;
	}
	Tcb* self = t_current ? t_current : &g_no_task;
	point(Call::take);
	Lock lk(S().m);
	if (m->recursive && m->owner == self) {
		m->count++;
		return true;
	}
	if (m->owner && (timeout == 0 || !t_current)) {
		lk.unlock();
		api_call();
		return false;
	}
	return take(lk, m, timeout_to_wake(timeout));
}

bool mutex_give(mutex_t mutex) {
	auto* m = static_cast<SimMutex*>(mutex);
	if (!m) {
		errno = EINVAL;
		return false;
	}
	Tcb* self = t_current ? t_current : &g_no_task;
	point(Call::give);
	Lock lk(S().m);
	if (m->owner != self && m->owner != &g_no_task) return false;
	if (m->recursive && --m->count > 0) return true;
	give(lk, m);
	return true;
}

bool mutex_recursive_take(mutex_t mutex, uint32_t timeout) { return mutex_take(mutex, timeout); }

bool mutex_recursive_give(mutex_t mutex) { return mutex_give(mutex); }

}  // namespace c
}  // namespace pros

// vexsim's own, for the route runner (vexsim/bridge/cpp/route/lemlib.cpp)
void vexsim_follow_tasks(void* mutex, void (*started)(std::uint32_t), void (*ended)(std::uint32_t)) {
	Lock lk(S().m);
	F().mutex = static_cast<SimMutex*>(mutex);
	F().started = started;
	F().ended = ended;
}

std::uint32_t vexsim_followed_count(void) {
	Lock lk(S().m);
	return F().count;
}
}
