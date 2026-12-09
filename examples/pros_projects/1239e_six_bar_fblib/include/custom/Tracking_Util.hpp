#ifndef TRACKING_UTIL_HPP
#define TRACKING_UTIL_HPP

#include <chrono>
#include <cstdint>  // vexsim
#include <math.h>
#include "pros/rtos.hpp"  // vexsim

// FBLib port: the angle conversions and constants that used to be here (vexToStd, stdToVex, botToTrig,
// degToRad, mmToInch, INV_PI, FIELD_HALF_LENGTH, ...) are FBLib's now: FBLIB::vexToStdRad(),
// FBLIB::stdRadToVexDeg(), FBLIB::botHeadingToTrig(), FBLIB::degToRad(), FBLIB::MM_TO_INCH,
// FBLIB::Field::FIELD_HALF_WALL. Only the Timer is left, for the MCL log and benchmark.

// Timer
enum class TimeUnit { SECOND, MILLISECOND };

// vexsim: Timer reads the brain's clock (pros::micros()) instead of std::chrono's. In the
// simulator the robot's time is simulated, so wall-clock time is unrelated to it; on the
// robot both clocks agree, so this behaves the same there.
class Timer {
    public:
        Timer(float timeoutMs_ = 0) : timeoutMs(timeoutMs_), startTime(pros::micros()) {};

        void reset() {
            startTime = pros::micros();
        };

        void hardReset(float newTimeoutMs) {
            timeoutMs = newTimeoutMs;
            reset();
        };

        bool timeIsUp() const {
            return elapsedMs() > timeoutMs;
        };

        float timeLeft(TimeUnit unit = TimeUnit::MILLISECOND) const {
            float e = elapsedMs();
            if (unit == TimeUnit::SECOND) return e < timeoutMs ? ((timeoutMs - e) * 0.001f) : 0.0f;
            return e < timeoutMs ? (timeoutMs - e) : 0;
        };

        float elapsed(TimeUnit unit = TimeUnit::MILLISECOND) const {
            float ms = elapsedMs();
            return (unit == TimeUnit::SECOND) ? (ms * 0.001f) : ms;
        };

        float timeoutMs;
        std::uint64_t startTime;  // vexsim: microseconds (was a std::chrono time_point)

        float elapsedMs() const {
            return (pros::micros() - startTime) * 0.001f;
        };
};

#endif
