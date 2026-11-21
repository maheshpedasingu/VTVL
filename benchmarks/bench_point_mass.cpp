// bench_point_mass - headless physics benchmark (requirement PER-01).
//
// Runs a scenario repeatedly with no telemetry output and reports physics
// ticks per second. Telemetry is off so the number measures the simulation,
// not the disk. Use a Release build: debug builds can be 10-100x slower.
//
// Usage: vtvl_bench <scenario.toml> [repetitions]
// Report the median of the printed runs, with build type, power mode and commit
// (Hardware Report, "How each estimate becomes a measurement").

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <vector>

#include "sim/executive.hpp"
#include "sim/scenario.hpp"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: vtvl_bench <scenario.toml> [repetitions]\n");
        return 2;
    }
    const int reps = (argc >= 3) ? std::max(1, std::atoi(argv[2])) : 5;
    try {
        const vtvl::sim::Scenario sc = vtvl::sim::load_scenario(argv[1]);
        std::vector<double> rates;
        for (int i = 0; i < reps; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const vtvl::sim::RunResult r = vtvl::sim::run_simulation(sc, nullptr);
            const auto t1 = std::chrono::steady_clock::now();
            const double secs = std::chrono::duration<double>(t1 - t0).count();
            const double rate = static_cast<double>(r.ticks) / secs;
            rates.push_back(rate);
            std::printf("run %d: %lld ticks (%.1f s simulated) in %.4f s wall = %.3g ticks/s, %.0fx real time\n", i + 1,
                        static_cast<long long>(r.ticks), r.t_end_s, secs, rate, r.t_end_s / secs);
        }
        std::sort(rates.begin(), rates.end());
        std::printf("median: %.3g ticks/s\n", rates[rates.size() / 2]);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
