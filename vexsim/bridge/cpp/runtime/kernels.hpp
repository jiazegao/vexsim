#pragma once
// Shared by the native host and the generated PROS calibration program.
// Each invocation has a fixed amount of work. Time complete batches only.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace vexsim_cpu {
constexpr const char* keys[] = {"trig", "rays", "branch", "stream64", "stream1024", "mat2", "mat3"};
constexpr int count = sizeof(keys) / sizeof(*keys);
struct Kernels {
    std::vector<float> data;
    volatile float sink = 0;
    Kernels() : data(262144) {
        uint32_t s = 37;
        for (float& f : data) {
            s = s * 1664525u + 1013904223u;
            f = float(s >> 8) / 16777216.0f;
        }
    }
    void run(int k) {
        const float* a = data.data();
        float total = 0;
        if (k == 0) {
            for (int i = 0; i < 2048; ++i)
                total += std::sin(6.28f * a[i]) * std::cos(3.14f * a[i+1]);
        } else if (k == 1) {
            for (int i = 0; i < 64; ++i) {
                float x = a[i+160], y = a[i+224], near = 2;
                for (int j = 0; j < 160; j += 4) {
                    float dx = a[j+2]-a[j], dy = a[j+3]-a[j+1], det = x*dy-y*dx;
                    if (std::abs(det) < 1e-6f) continue;
                    float t = (a[j]*dy-a[j+1]*dx)/det, u = (a[j]*y-a[j+1]*x)/det;
                    if (t > 0 && u >= 0 && u <= 1) near = std::min(t, near);
                }
                total += near;
            }
        } else if (k == 2) {
            uint32_t s = 42;
            for (int i = 0; i < 8192; ++i)
                s = s & 1024 ? s * 1664525u + 1013904223u : (s ^ (s << 5)) + 17;
            total = float(s);
        } else if (k <= 4) {
            int size = k == 3 ? 16384 : 262144;
            for (int i = 0; i < size; ++i) total += a[i];
        } else {
            int n = k - 3;
            for (int p = 0; p < 512; ++p, a += 2*n*n)
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j) {
                        float v = 0;
                        for (int q = 0; q < n; ++q) v += a[i*n+q] * a[n*n+q*n+j];
                        total += v;
                    }
        }
        sink = total;
    }
    // Microseconds per complete invocation. Exclude setup and the warmup pass.
    template<class Clock>
    double time(int k, uint32_t budget_us, Clock clock) {
        run(k);
        const auto start = clock();
        uint64_t elapsed = 0, runs = 0;
        do {
            for (int i = 0; i < 4; ++i) run(k);
            runs += 4;
            elapsed = clock() - start;
        } while (elapsed < budget_us);
        return double(elapsed) / runs;
    }
};
} // namespace vexsim_cpu
