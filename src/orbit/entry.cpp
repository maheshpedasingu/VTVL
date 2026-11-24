// entry.cpp - see entry.hpp.
#include "orbit/entry.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "orbit/constants.hpp"
#include "orbit/dop853.hpp"
#include "orbit/frames.hpp"
#include "orbit/propagator.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::orbit::entry {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kUssaRadius = 6356766.0;  // USSA-1976 r0 for geopotential altitude

// Isothermal continuation above 86 km: rho(86 km) and the scale height there.
struct Top {
    double rho;
    double scale_height;
};

Top top() {
    static const Top t = [] {
        namespace u = world::ussa1976;
        const double z = u::kTopGeometricM;
        const auto s = world::ussa1976_state(z, kUssaRadius);
        const double g = u::kG0 * (kUssaRadius / (kUssaRadius + z)) * (kUssaRadius / (kUssaRadius + z));
        return Top{s.density_kg_m3, u::kGasConstant * s.temperature_k / (u::kMolarMass * g)};
    }();
    return t;
}

double altitude_of(const core::Vec3& r) { return ecef_to_geodetic(r).h; }  // rotation about z keeps h

Loads aero(const State& s, double bank, const Vehicle& veh, const Options& opt) {
    const double h = altitude_of(s.r);
    const double rho = density(h, opt);
    const core::Vec3 vr = air_velocity(s, opt);
    const double vn = core::norm(vr);
    if (rho <= 0.0 || vn <= 0.0) {
        return {{}, rho, vn};
    }
    const core::Vec3 vh = vr / vn;
    const core::Vec3 up = core::normalized(s.r);
    core::Vec3 l0 = up - core::dot(up, vh) * vh;  // "lift up": perpendicular to v, toward up
    const double ln = core::norm(l0);
    l0 = ln > 0.0 ? l0 / ln : core::Vec3{};
    const core::Vec3 side = core::cross(vh, l0);
    const core::Vec3 lift = std::cos(bank) * l0 + std::sin(bank) * side;
    const double k = 0.5 * rho * vn * vn / veh.ballistic_coefficient;
    return {k * (-1.0 * vh + veh.lift_to_drag * lift), rho, vn};
}

}  // namespace

core::Vec3 air_velocity(const State& s, const Options& opt) {
    if (!opt.rotating_atmosphere) {
        return s.v;
    }
    return s.v - core::cross(core::Vec3{0.0, 0.0, earth::kRotationRate}, s.r);
}

Loads aero_loads(const State& s, double bank, const Vehicle& v, const Options& opt) { return aero(s, bank, v, opt); }

double density(double z, const Options& opt) {
    if (opt.test_rho0 > 0.0) {
        return opt.density_scale * opt.test_rho0 * std::exp(-z / opt.test_scale_height);
    }
    if (z <= world::ussa1976::kTopGeometricM) {
        return opt.density_scale * world::ussa1976_state(std::max(z, 0.0), kUssaRadius).density_kg_m3;
    }
    if (opt.upper_air == UpperAir::Vacuum) {
        return 0.0;
    }
    const Top t = top();
    return opt.density_scale * t.rho * std::exp(-(z - world::ussa1976::kTopGeometricM) / t.scale_height);
}

const char* to_string(Outcome o) {
    switch (o) {
        case Outcome::Captured:
            return "captured";
        case Outcome::SkippedOut:
            return "skipped out";
        case Outcome::TimeLimit:
            return "time limit";
    }
    return "?";
}

double flight_path_angle(const State& s) {
    return std::asin(core::dot(s.r, s.v) / (core::norm(s.r) * core::norm(s.v)));
}

State with_flight_path_angle(const State& ref, double fpa) {
    const core::Vec3 up = core::normalized(ref.r);
    core::Vec3 horiz = ref.v - core::dot(ref.v, up) * up;
    if (core::norm(horiz) <= 0.0) {
        throw std::invalid_argument("entry: vertical reference velocity has no heading");
    }
    horiz = core::normalized(horiz);
    return {ref.r, core::norm(ref.v) * (std::cos(fpa) * horiz + std::sin(fpa) * up)};
}

Result fly(const State& s0, double bank, const Vehicle& veh, const Options& opt) {
    GravityModel g;
    g.kind = opt.j2 ? Gravity::J2 : Gravity::PointMass;
    const auto rhs = [&](double, const std::array<double, 6>& y) {
        const State s{{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
        const core::Vec3 a = gravity_acceleration(g, s.r) + aero(s, bank, veh, opt).accel;
        return std::array<double, 6>{y[3], y[4], y[5], a.x, a.y, a.z};
    };
    IntegrationOptions io;
    io.rtol = opt.rtol;
    io.atol = 1e-6;
    Result out;
    std::array<double, 6> y{s0.r.x, s0.r.y, s0.r.z, s0.v.x, s0.v.y, s0.v.z};
    double t = 0.0;
    bool been_below = false;
    out.min_altitude = altitude_of(s0.r);
    // Loads sampled every opt.sample seconds; the peak is refined by a parabola through the
    // largest sample and its neighbours.
    double g_prev2 = 0.0, g_prev = 0.0, q_prev = 0.0;
    const auto sample = [&](const State& s) {
        const Loads l = aero(s, bank, veh, opt);
        const double n = core::norm(l.accel) / kG0;
        const double qdot = l.rho > 0.0 ? kSuttonGraves * std::sqrt(l.rho / veh.nose_radius) * l.speed * l.speed * l.speed : 0.0;
        return std::pair<double, double>{n, qdot};
    };
    {
        const auto [n, q] = sample(s0);
        g_prev = n;
        q_prev = q;
    }
    while (t < opt.max_time) {
        const double tn = t + opt.sample;
        const auto r = integrate_dop853<6>(rhs, t, y, tn, io);
        if (!r.ok) {
            throw std::runtime_error("entry: integration failed: " + r.error);
        }
        y = r.y;
        t = tn;
        const State s{{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
        const auto [n, q] = sample(s);
        out.heat_load += 0.5 * (q + q_prev) * opt.sample;
        out.peak_heat_flux = std::max(out.peak_heat_flux, q);
        // Largest sample so far, with its time; at a local maximum, refine by the vertex of the
        // parabola through it and its two neighbours.
        if (n > out.peak_g) {
            out.peak_g = n;
            out.peak_g_time = t;
        }
        if (g_prev > n && g_prev >= g_prev2 && g_prev >= out.peak_g) {
            const double den = g_prev2 - 2.0 * g_prev + n;  // < 0 at a maximum
            const double off = den < 0.0 ? 0.5 * (g_prev2 - n) / den : 0.0;  // in samples from t - sample
            out.peak_g = g_prev - 0.25 * (g_prev2 - n) * off;
            out.peak_g_time = t - opt.sample + off * opt.sample;
        }
        g_prev2 = g_prev;
        g_prev = n;
        q_prev = q;
        const double h = altitude_of(s.r);
        out.min_altitude = std::min(out.min_altitude, h);
        if (h < opt.interface_altitude - 1.0) {
            been_below = true;
        }
        if (h < opt.capture_altitude) {
            out.outcome = Outcome::Captured;
            out.duration = t;
            out.final_state = s;
            return out;
        }
        if (been_below && h > opt.interface_altitude && core::dot(s.r, s.v) > 0.0) {
            out.outcome = Outcome::SkippedOut;
            out.duration = t;
            out.final_state = s;
            return out;
        }
    }
    out.outcome = Outcome::TimeLimit;
    out.duration = t;
    out.final_state = {{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
    return out;
}

Corridor corridor(const State& ref, const Vehicle& veh, const Limits& lim, const Options& opt) {
    Corridor c;
    constexpr double lo = -30.0, hi = -0.2;  // search range [deg]
    const auto fly_at = [&](double fpa_deg, double bank) {
        return fly(with_flight_path_angle(ref, fpa_deg * kDeg), bank, veh, opt);
    };
    // Shallow edge, lift down: steeper than the edge is captured, shallower skips out.
    {
        double a = lo, b = hi;  // a captured, b skips
        if (fly_at(a, std::numbers::pi).outcome != Outcome::Captured) {
            c.error = "lift-down entry at -30 deg does not capture";
            return c;
        }
        const Result at_b = fly_at(b, std::numbers::pi);
        if (at_b.outcome == Outcome::Captured) {
            c.has_skip_boundary = false;  // below orbital speed: no skip-out at any angle searched
            c.shallow_deg = b;
            c.shallow_edge = at_b;
        } else {
            while (b - a > 1e-5) {
                const double m = 0.5 * (a + b);
                (fly_at(m, std::numbers::pi).outcome == Outcome::Captured ? a : b) = m;
            }
            c.shallow_deg = a;
            c.shallow_edge = fly_at(a, std::numbers::pi);
        }
    }
    // Steep edge, lift up: peak deceleration equals the limit.
    {
        double a = lo, b = hi;  // a over the limit, b under it
        if (!(fly_at(a, 0.0).peak_g > lim.max_g)) {
            c.error = "lift-up entry at -30 deg stays under the deceleration limit";
            return c;
        }
        if (!(fly_at(b, 0.0).peak_g < lim.max_g)) {
            c.error = "lift-up entry at -0.2 deg exceeds the deceleration limit";
            return c;
        }
        while (b - a > 1e-5) {
            const double m = 0.5 * (a + b);
            (fly_at(m, 0.0).peak_g > lim.max_g ? a : b) = m;
        }
        c.steep_deg = b;
        c.steep_edge = fly_at(b, 0.0);
    }
    c.ok = c.steep_deg < c.shallow_deg;
    if (!c.ok) {
        c.error = "no corridor: the deceleration limit is reached before the skip-out boundary";
    }
    return c;
}

}  // namespace vtvl::orbit::entry
