// propagator.cpp - see propagator.hpp.
#include "orbit/propagator.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace vtvl::orbit {

State moon_state(const GravityModel& g, double t) {
    if (g.kind == Gravity::EarthMoonSun) {
        if (g.moon_ephemeris == nullptr) {
            throw std::invalid_argument("G3 needs a Moon ephemeris");
        }
        return g.moon_ephemeris->state(g.epoch_tdb_s + t);
    }
    return moon::state(g.epoch_tdb_s + t, g.moon);
}

double moon_gm(const GravityModel& g) {
    return g.kind == Gravity::EarthMoonSun && g.moon_ephemeris != nullptr ? g.moon_ephemeris->gm() : g.moon_gm;
}

namespace {

// Third body of gravitational parameter gm at r_b (Earth-centred): direct pull on the
// spacecraft minus its pull on the Earth.
core::Vec3 third_body(double gm, const core::Vec3& r, const core::Vec3& rb) {
    const core::Vec3 d = r - rb;
    const double dn = core::norm(d), rbn = core::norm(rb);
    return -gm * (d / (dn * dn * dn) + rb / (rbn * rbn * rbn));
}

}  // namespace

core::Vec3 gravity_acceleration(const GravityModel& g, const core::Vec3& r, double t) {
    const double r2 = core::dot(r, r);
    const double rn = std::sqrt(r2);
    core::Vec3 a = (-g.mu / (r2 * rn)) * r;
    if (g.kind != Gravity::PointMass) {
        const double z2 = r.z * r.z / r2;
        const double k = -1.5 * g.j2 * g.mu * g.radius * g.radius / (r2 * r2 * rn);
        a += core::Vec3{k * r.x * (1.0 - 5.0 * z2), k * r.y * (1.0 - 5.0 * z2), k * r.z * (3.0 - 5.0 * z2)};
    }
    if (g.kind == Gravity::EarthMoon) {
        a += third_body(g.moon_gm, r, moon::position(g.epoch_tdb_s + t, g.moon));
    } else if (g.kind == Gravity::EarthMoonSun) {
        if (g.moon_ephemeris == nullptr || g.sun_ephemeris == nullptr) {
            throw std::invalid_argument("G3 needs Moon and Sun ephemerides");
        }
        a += third_body(g.moon_ephemeris->gm(), r, g.moon_ephemeris->position(g.epoch_tdb_s + t));
        a += third_body(g.sun_ephemeris->gm(), r, g.sun_ephemeris->position(g.epoch_tdb_s + t));
    }
    return a;
}

core::Vec3 drag_acceleration(const GravityModel& g, const core::Vec3& r, const core::Vec3& v) {
    if (!(g.drag_bc > 0.0)) return {0.0, 0.0, 0.0};
    const double h = norm(r) - earth::kRadius;
    if (h < 100e3) throw std::runtime_error("the orbit decayed below 100 km (drag)");
    const double rho = g.drag_rho_ref * std::exp(-(h - g.drag_h_ref) / g.drag_scale);
    const core::Vec3 va = v - cross(core::Vec3{0.0, 0.0, earth::kRotationRate}, r);
    return va * (-0.5 * rho * norm(va) / g.drag_bc);
}

PropagationResult propagate(const State& s0, double t0, double t1, const GravityModel& g,
                            const IntegrationOptions& opt) {
    const auto rhs = [&g](double t, const std::array<double, 6>& y) {
        core::Vec3 a = gravity_acceleration(g, {y[0], y[1], y[2]}, t);
        if (g.drag_bc > 0.0) a += drag_acceleration(g, {y[0], y[1], y[2]}, {y[3], y[4], y[5]});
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
