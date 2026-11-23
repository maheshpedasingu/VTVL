// propagator.cpp - see propagator.hpp.
#include "orbit/propagator.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace vtvl::orbit {

core::Vec3 gravity_acceleration(const GravityModel& g, const core::Vec3& r, double t) {
    const double r2 = core::dot(r, r);
    const double rn = std::sqrt(r2);
    core::Vec3 a = (-g.mu / (r2 * rn)) * r;
    if (g.kind == Gravity::J2 || g.kind == Gravity::EarthMoon) {
        const double z2 = r.z * r.z / r2;
        const double k = -1.5 * g.j2 * g.mu * g.radius * g.radius / (r2 * r2 * rn);
        a += core::Vec3{k * r.x * (1.0 - 5.0 * z2), k * r.y * (1.0 - 5.0 * z2), k * r.z * (3.0 - 5.0 * z2)};
    }
    if (g.kind == Gravity::EarthMoon) {
        const core::Vec3 rm = moon::position(g.epoch_tdb_s + t, g.moon);
        const core::Vec3 d = r - rm;
        const double dn = core::norm(d), rmn = core::norm(rm);
        a -= g.moon_gm * (d / (dn * dn * dn) + rm / (rmn * rmn * rmn));
    }
    return a;
}

PropagationResult propagate(const State& s0, double t0, double t1, const GravityModel& g,
                            const IntegrationOptions& opt) {
    const auto rhs = [&g](double t, const std::array<double, 6>& y) {
        const core::Vec3 a = gravity_acceleration(g, {y[0], y[1], y[2]}, t);
        return std::array<double, 6>{y[3], y[4], y[5], a.x, a.y, a.z};
    };
    const std::array<double, 6> y0{s0.r.x, s0.r.y, s0.r.z, s0.v.x, s0.v.y, s0.v.z};
    const auto r = integrate_dop853<6>(rhs, t0, y0, t1, opt);
    PropagationResult out;
    out.state = {{r.y[0], r.y[1], r.y[2]}, {r.y[3], r.y[4], r.y[5]}};
    out.t = r.t;
    out.steps = r.steps;
    out.rejected = r.rejected;
    out.evaluations = r.evaluations;
    out.ok = r.ok;
    out.error = r.error;
    return out;
}

std::vector<PropagationResult> propagate_to(const State& s0, double t0, const std::vector<double>& times,
                                            const GravityModel& g, const IntegrationOptions& opt) {
    std::vector<PropagationResult> out;
    State s = s0;
    double t = t0;
    for (double tk : times) {
        if (tk < t) {
            throw std::invalid_argument("propagate_to: times must increase");
        }
        auto r = propagate(s, t, tk, g, opt);
        if (!r.ok) {
            out.push_back(r);
            break;
        }
        s = r.state;
        t = tk;
        out.push_back(r);
    }
    return out;
}

}  // namespace vtvl::orbit
