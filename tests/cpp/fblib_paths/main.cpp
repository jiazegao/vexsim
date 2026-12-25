// FBLib's own paths (curveThrough(), its Path.cpp, which this is compiled with), for
// tests/test_fblib.py to hold the maker's drawing of them to. Each line of the input is a path:
//   X Y TRAVEL END SMOOTH COUNT X1 Y1 X2 Y2...   inches, radians (END: nan for none), 0 or 1
// and what's printed is each path's places, a line each (s x y heading curvature), then "."
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "FBLib/Movement_Control/Path.hpp"

int main() {
	double x, y, travel;
	std::string end;
	int smooth, count;
	while (std::cin >> x >> y >> travel >> end >> smooth >> count) {
		std::vector<FBLIB::Pose> points(count);
		for (FBLIB::Pose& p : points) std::cin >> p.x >> p.y;
		for (const FBLIB::PathPoint& p : FBLIB::curveThrough(x, y, travel, points, std::stod(end), smooth != 0))
			std::printf("%.12g %.12g %.12g %.12g %.12g\n", p.s, p.x, p.y, p.heading, p.curvature);
		std::puts(".");
	}
}
