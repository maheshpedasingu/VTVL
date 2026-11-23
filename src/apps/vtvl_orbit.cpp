// vtvl_orbit - orbit propagation from the command line (Phase 12).
//
//   vtvl_orbit propagate <pointmass|j2> <rtol> <atol> x y z vx vy vz t0 t1 [t2 ...]
//   vtvl_orbit kepler x y z vx vy vz dt
//   vtvl_orbit elements x y z vx vy vz
// SI units, Earth-centred inertial frame, Earth constants of orbit/constants.hpp. Prints one
// JSON object on stdout with every number written to 17 significant digits, so the Python
// cross-check (python/vtvl/orbit.py, ORB-V10) compares exact binary values.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include "orbit/constants.hpp"
#include "orbit/kepler.hpp"
#include "orbit/propagator.hpp"

namespace {

using vtvl::orbit::State;

int usage() {
    std::fprintf(stderr,
                 "usage:\n"
                 "  vtvl_orbit propagate <pointmass|j2> <rtol> <atol> x y z vx vy vz t0 t1 [t2 ...]\n"
                 "  vtvl_orbit kepler x y z vx vy vz dt\n"
                 "  vtvl_orbit elements x y z vx vy vz\n");
    return 2;
}

double num(const char* s) {
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    if (end == s || *end != '\0') {
        throw std::invalid_argument(std::string("not a number: ") + s);
    }
    return v;
}

State state_from(char** a) { return {{num(a[0]), num(a[1]), num(a[2])}, {num(a[3]), num(a[4]), num(a[5])}}; }

void print_state(const State& s) {
    std::printf("\"r\": [%.17g, %.17g, %.17g], \"v\": [%.17g, %.17g, %.17g]", s.r.x, s.r.y, s.r.z, s.v.x, s.v.y,
                s.v.z);
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2) {
            return usage();
        }
        const std::string mode = argv[1];
        if (mode == "propagate") {
            if (argc < 13) {
                return usage();
            }
            vtvl::orbit::GravityModel g;
            const std::string model = argv[2];
            if (model == "pointmass") {
                g.kind = vtvl::orbit::Gravity::PointMass;
            } else if (model == "j2") {
                g.kind = vtvl::orbit::Gravity::J2;
            } else {
                return usage();
            }
            vtvl::orbit::IntegrationOptions opt;
            opt.rtol = num(argv[3]);
            opt.atol = num(argv[4]);
            const State s0 = state_from(argv + 5);
            const double t0 = num(argv[11]);
            std::vector<double> times;
            for (int k = 12; k < argc; ++k) {
                times.push_back(num(argv[k]));
            }
            const auto res = vtvl::orbit::propagate_to(s0, t0, times, g, opt);
            std::printf("{\"samples\": [");
            bool ok = true;
            for (std::size_t k = 0; k < res.size(); ++k) {
                std::printf("%s{\"t\": %.17g, ", k ? ", " : "", res[k].t);
                print_state(res[k].state);
                std::printf(", \"steps\": %ld, \"rejected\": %ld, \"evaluations\": %ld}", res[k].steps,
                            res[k].rejected, res[k].evaluations);
                ok = ok && res[k].ok;
            }
            std::printf("], \"ok\": %s}\n", ok && res.size() == times.size() ? "true" : "false");
            return ok ? 0 : 1;
        }
        if (mode == "kepler") {
            if (argc != 9) {
                return usage();
            }
            const auto s = vtvl::orbit::kepler_propagate(state_from(argv + 2), num(argv[8]), vtvl::orbit::earth::kMu);
            std::printf("{");
            print_state(s);
            std::printf("}\n");
            return 0;
        }
        if (mode == "elements") {
            if (argc != 8) {
                return usage();
            }
            const State s = state_from(argv + 2);
            const auto o = vtvl::orbit::state_to_elements(s.r, s.v, vtvl::orbit::earth::kMu);
            std::printf(
                "{\"a\": %.17g, \"e\": %.17g, \"i\": %.17g, \"raan\": %.17g, \"argp\": %.17g, \"nu\": %.17g, "
                "\"energy\": %.17g, \"h\": %.17g, \"period_s\": ",
                o.el.a, o.el.e, o.el.i, o.el.raan, o.el.argp, o.el.nu, o.energy, o.h);
            // JSON has no infinity: an open orbit's period is written as null.
            if (std::isfinite(o.period_s)) {
                std::printf("%.17g}\n", o.period_s);
            } else {
                std::printf("null}\n");
            }
            return 0;
        }
        return usage();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "vtvl_orbit: %s\n", e.what());
        return 1;
    }
}
