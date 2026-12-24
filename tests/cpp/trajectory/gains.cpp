// Build with the same C++17 compiler as main.cpp, with -O2. Time only
// construction of the tracking table, including allocation. Report ns per build.
#include <chrono>
#include <cstdio>
#include "vexsim/trajectory.hpp"

int main() {
	vexsim::Limits l;
	l.maxVelocity = 61.3;
	l.maxAccel = 221.2;
	l.trackWidth = 12;
	l.kS = .762;
	l.kV = .1375;
	l.kA = .0169;
	l.kT = .791;
	volatile double checksum = 0;
	std::puts("lateral,states,bytes,peak_volts,mean_ns");
	for (double limit : {12.9, 30.0}) {
		l.maxLateralAccel = limit;
		const auto plan = vexsim::planPath(-40, -20, 0, {{-10,-20},{10,10},{40,10}},
		                                   true, NAN, l.maxVelocity, l);
		double peak = 0;
		for (auto& s : plan) {
			for (int side : {-1,1}) {
				double v = s.v + side * 6 * s.omega, a = s.a + side * 6 * s.alpha;
				double u = l.kS * ((v > .001) - (v < -.001)) + l.kV * v + l.kA * a
				           + side * l.kT * std::tanh(s.omega / .15);
				peak = std::max(peak, std::fabs(u));
			}
		}
		if (peak > l.maxVolts + 1e-9) return 1;
		using Clock = std::chrono::steady_clock;
		for (int batch = -1; batch < 101; batch++) {
			const auto start = Clock::now();
			for (int i = 0; i < 100; ++i) {
				auto table = vexsim::ltvGains(plan);
				checksum += table[i].wy;
			}
			double ns = std::chrono::duration<double, std::nano>(Clock::now() - start).count();
			if (batch >= 0)
				std::printf("%.1f,%zu,%zu,%.9f,%.2f\n", limit, plan.size(),
				            plan.size()*sizeof(vexsim::Gain), peak, ns / 100);
		}
	}
	return std::isfinite(checksum) && checksum > 0 ? 0 : 2;
}
