// Stands in for another program that keeps taking this one's processor away: for 2 ms in every 4,
// from before main() until rival_ends(). (Windows only: the thread clock's scale is found out there.)
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <thread>

static std::atomic<bool> running{false};

static void take_turns() {
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
	HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, 2 /* high resolution */, TIMER_ALL_ACCESS);
	while (running) {
		const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(2);
		while (std::chrono::steady_clock::now() < end) {
		}
		LARGE_INTEGER wait;
		wait.QuadPart = -20000;  // 2 ms, in steps of 100 ns
		SetWaitableTimer(timer, &wait, 0, nullptr, nullptr, 0);
		WaitForSingleObject(timer, INFINITE);
	}
}

static struct Rival {
	Rival() {
		const char* test = std::getenv("VEXSIM_TEST");
		if (!test || std::strcmp(test, "cpu_rival") != 0) return;
		SetProcessAffinityMask(GetCurrentProcess(), 1);  // one processor for both
		running = true;
		std::thread(take_turns).detach();
	}
} rival;

void rival_ends() { running = false; }
#else
void rival_ends() {}
#endif
