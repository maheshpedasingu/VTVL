// recovery.cpp - see recovery.hpp (Phase 19).
#include "orbit/recovery.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "orbit/ascent.hpp"
#include "orbit/dop853.hpp"
#include "orbit/frames.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::orbit::recovery {

using core::Vec3;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kUssaR0 = 6356766.0;
// Sutton-Graves for air (as entry.hpp, from NASA TR R-376 Table II): k = 0.1112 / (2 sqrt(101325)).
const double kSuttonGraves = 0.1112 / (2.0 * std::sqrt(101325.0));
constexpr double kInf = std::numeric_limits<double>::infinity();

Vec3 pos(const Y& y) { return {y[0], y[1], y[2]}; }
Vec3 vel(const Y& y) { return {y[3], y[4], y[5]}; }
Vec3 rot_z(const Vec3& a, double th) {
    const double c = std::cos(th);
    const double s = std::sin(th);
    return {c * a.x - s * a.y, s * a.x + c * a.y, a.z};
}
Vec3 omega_cross(const Vec3& r) { return cross(Vec3{0.0, 0.0, earth::kRotationRate}, r); }
double height(const Y& y) { return ecef_to_geodetic(pos(y)).h; }

Vec3 gravity(const Vec3& r) {
    const double rr = norm(r);
    const double c = 1.5 * earth::kJ2 * (earth::kRadius / rr) * (earth::kRadius / rr);
    const double s = 5.0 * (r.z / rr) * (r.z / rr);
    const double f = -earth::kMu / (rr * rr * rr);
    return {f * r.x * (1.0 + c * (1.0 - s)), f * r.y * (1.0 + c * (1.0 - s)), f * r.z * (1.0 + c * (3.0 - s))};
}

// A burn or coast command held over a segment.
struct Cmd {
    Vec3 u{1.0, 0.0, 0.0};   // ECI unit
    double fraction{0.0};    // engine subset; 0: coasting
    double accel{kInf};      // commanded thrust acceleration [m/s^2]; inf: as much as allowed
};

struct Atmo {
    double p{0.0};
    double rho{0.0};
};

Atmo air(const Environment& e, double h) {
    const auto a = world::ussa1976_state(h, kUssaR0);
    return {a.pressure_pa, a.density_kg_m3 * e.density_scale};
}

// Air-relative velocity (ECI): v - omega x r - wind; the wind is horizontal, along the local east
// and north at the vehicle (taken in the ECI frame at the same longitude, which is the same
// direction), and zero above the ceiling (P20-04).
Vec3 v_air(const Environment& e, const Y& y) {
    const Vec3 r = pos(y);
    Vec3 w = vel(y) - omega_cross(r);
    if (e.wind_east != 0.0 || e.wind_north != 0.0) {
        const auto g = ecef_to_geodetic(r);  // latitude and height do not depend on the rotation
        if (g.h < e.wind_ceiling) {
            const Vec3 east{-std::sin(g.lon), std::cos(g.lon), 0.0};
            const Vec3 up{std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
            const Vec3 north = cross(up, east);
            w = w - east * e.wind_east - north * e.wind_north;
        }
    }
    return w;
}

// Thrust [N] for a command at mass m and ambient pressure p (throttle law of recovery.hpp).
double thrust(const Booster& b, const Cmd& c, double m, double p) {
    if (c.fraction <= 0.0) return 0.0;
    const double isp = ascent::isp_at_pressure(b.isp_sl, b.isp_vac, p);
    const double f_av = b.mdot(c.fraction) * kG0 * isp;
    const double want = std::min(c.accel, b.max_accel_g * kG0) * m;
    const double thr = std::clamp(want / f_av, b.throttle_min, b.throttle_max);
    return std::min(thr * f_av, b.max_accel_g * kG0 * m);  // P19-09: never above the limit
}

Y rhs(const Booster& b, const Environment& env, const Cmd& c, const Y& y) {
    const Vec3 r = pos(y);
    const Vec3 v = vel(y);
    const double m = y[6];
    const Atmo a = air(env, height(y));
    const double f = thrust(b, c, m, a.p);
    Vec3 acc = gravity(r) + c.u * (f / m);
    if (a.rho > 0.0) {
        const Vec3 vr = v_air(env, y);
        acc = acc + vr * (-0.5 * a.rho * norm(vr) * b.cd * b.area() / m);
    }
    const double isp = ascent::isp_at_pressure(b.isp_sl, b.isp_vac, a.p);
    return {v.x, v.y, v.z, acc.x, acc.y, acc.z, f > 0.0 ? -f / (kG0 * isp) : 0.0, f / m};
}

struct Ctx {
    const Booster& b;
    const Site& site;
    const GateTolerance& tol;
    const Limits& lim;
    const Guidance& g;
    const Options& o;
    Frames fr;
    long steps{0};
};

IntegrationResult<8> integrate(Ctx& c, const Cmd& cmd, double t0, const Y& y0, double t1) {
    IntegrationOptions io;
    io.rtol = c.o.rtol;
    io.atol = c.o.atol;
    io.max_steps = std::max(3L, static_cast<long>(std::ceil(c.o.max_steps_per_second * std::abs(t1 - t0))));
    auto r = integrate_dop853<8>([&](double, const Y& y) { return rhs(c.b, c.o.env, cmd, y); }, t0, y0, t1, io);
    c.steps += r.steps;
    if (!r.ok) throw std::runtime_error("recovery: integration failed (" + r.error + ") at t = " + std::to_string(t0));
    return r;
}

// Root of g on [t0, t1] (g(t0) > 0 >= g(t1)) by bisection on re-integration, to
// kEventLocationTolerance (1e-9 s).
std::pair<double, Y> locate(Ctx& c, const Cmd& cmd, double t0, const Y& y0, double t1, const Y& y1,
                            const std::function<double(const Y&)>& g) {
    double a = t0;
    double bnd = t1;
    Y yb = y1;
    for (int i = 0; i < 80 && bnd - a > kEventLocationTolerance; ++i) {
        const double m = 0.5 * (a + bnd);
        const Y ym = integrate(c, cmd, t0, y0, m).y;
        if (g(ym) <= 0.0) {
            bnd = m;
            yb = ym;
        } else {
            a = m;
        }
    }
    return {bnd, yb};
}

struct Advance {
    double t{0.0};
    Y y{};
    bool depleted{false};
    bool ground{false};
};

// One segment with a fixed command; stops early at depletion (a burn) or at the ground.
Advance advance(Ctx& c, const Cmd& cmd, double t0, const Y& y0, double t1) {
    const Y y1 = integrate(c, cmd, t0, y0, t1).y;
    Advance out{t1, y1, false, false};
    const double dry = c.b.dry;
    double t_dep = kInf;
    Y y_dep{};
    if (cmd.fraction > 0.0 && y1[6] < dry) {
        auto [t, y] = locate(c, cmd, t0, y0, t1, y1, [dry](const Y& yy) { return yy[6] - dry; });
        t_dep = t;
        y_dep = y;
    }
    double t_gnd = kInf;
    Y y_gnd{};
    if (height(y1) < 0.0) {
        auto [t, y] = locate(c, cmd, t0, y0, t1, y1, [](const Y& yy) { return height(yy); });
        t_gnd = t;
        y_gnd = y;
    }
    if (t_dep < t_gnd && t_dep < kInf) out = {t_dep, y_dep, true, false};
    if (t_gnd <= t_dep && t_gnd < kInf) out = {t_gnd, y_gnd, false, true};
    return out;
}

Vec3 ecef_of(const Y& y, double t) { return rot_z(pos(y), -earth::kRotationRate * t); }
Vec3 eci_dir(const Vec3& ecef_dir, double t) { return rot_z(ecef_dir, earth::kRotationRate * t); }
Vec3 ground_vel_ecef(const Y& y, double t) { return rot_z(vel(y) - omega_cross(pos(y)), -earth::kRotationRate * t); }

double tower_axis_distance(const Frames& f, const Vec3& r_ecef) {
    const Vec3 d = r_ecef - f.tower;
    return std::hypot(dot(d, f.te), dot(d, f.tn));
}

// Closest horizontal approach to the tower axis along the chord a -> b (ECEF), so that sampled
// trajectories cannot step over the keep-out (P19-07) between samples.
double tower_axis_distance(const Frames& f, const Vec3& a, const Vec3& b) {
    const Vec3 da = a - f.tower;
    const Vec3 db = b - f.tower;
    const double ax = dot(da, f.te), ay = dot(da, f.tn);
    const double bx = dot(db, f.te), by = dot(db, f.tn);
    const double dx = bx - ax, dy = by - ay;
    const double l2 = dx * dx + dy * dy;
    const double k = l2 > 0.0 ? std::clamp(-(ax * dx + ay * dy) / l2, 0.0, 1.0) : 0.0;
    return std::hypot(ax + k * dx, ay + k * dy);
}

// Turn u toward want by at most max_angle (rad), on the great circle.
Vec3 turn(const Vec3& u, const Vec3& want, double max_angle) {
    const double c = std::clamp(dot(u, want), -1.0, 1.0);
    const double ang = std::acos(c);
    if (ang <= max_angle || ang < 1e-12) return want;
    Vec3 axis = cross(u, want);
    if (norm(axis) < 1e-12) {  // opposite: any perpendicular axis
        axis = cross(u, std::abs(u.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    }
    axis = normalized(axis);
    // Rodrigues rotation of u about axis by max_angle.
    const double s = std::sin(max_angle);
    const double k = std::cos(max_angle);
    return normalized(u * k + cross(axis, u) * s + axis * (dot(axis, u) * (1.0 - k)));
}

double angle(const Vec3& a, const Vec3& b) { return std::acos(std::clamp(dot(a, b), -1.0, 1.0)); }

double heat(const Booster& b, double rho, double vr) { return kSuttonGraves * std::sqrt(rho / b.nose_radius) * vr * vr * vr; }

}  // namespace

// --- Public helpers ---------------------------------------------------------------------------

double Booster::area() const { return std::numbers::pi * diameter * diameter / 4.0; }
double Booster::mdot(double fraction) const { return fraction * liftoff_rated_thrust / (kG0 * isp_sl); }

void Booster::validate() const {
    const auto need = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("recovery booster: ") + what);
    };
    need(dry > 0.0 && isp_sl > 0.0 && isp_vac >= isp_sl, "need dry > 0 and 0 < Isp_SL <= Isp_vac");
    need(liftoff_rated_thrust > 0.0, "liftoff-rated thrust must be > 0");
    for (const double f : {boostback_fraction, landing_fraction, entry_fraction}) need(f > 0.0 && f <= 1.0, "engine fractions must be in (0, 1]");
    need(throttle_min >= 0.0 && throttle_min <= throttle_max && throttle_max > 0.0 && throttle_max <= 1.0,
         "need 0 <= throttle_min <= throttle_max <= 1");
    need(max_accel_g > 0.0 && turn_rate_deg > 0.0, "acceleration limit and turn rate must be > 0");
    need(cd >= 0.0 && diameter > 0.0 && nose_radius > 0.0, "need Cd >= 0, diameter and nose radius > 0");
}

void Site::validate() const {
    const auto need = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("recovery site: ") + what);
    };
    need(pad_latitude_deg > -90.0 && pad_latitude_deg < 90.0, "pad latitude must be in (-90, 90)");
    need(catch_height > 0.0 && gate_height > catch_height, "need 0 < catch height < gate height");
    need(zone_radius > 0.0 && keepout_radius > 0.0, "zone and keep-out radii must be > 0");
    need(std::isfinite(site_lat_deg) == std::isfinite(site_lon_deg), "give both site latitude and longitude, or neither");
    need(!downrange() || (site_lat_deg > -90.0 && site_lat_deg < 90.0), "site latitude must be in (-90, 90)");
    // The geometry must be consistent: the zone wholly outside the keep-out.
    need(std::hypot(zone_e - (downrange() ? 0.0 : tower_e), zone_n - (downrange() ? 0.0 : tower_n)) - zone_radius > keepout_radius,
         "the abort zone must lie wholly outside the keep-out");
}

const char* to_string(Phase p) {
    switch (p) {
        case Phase::Flip: return "flip";
        case Phase::Boostback: return "boostback";
        case Phase::Coast: return "coast";
        case Phase::EntryBurn: return "entry-burn";
        case Phase::Descent: return "descent";
        case Phase::LandingBurn: return "landing-burn";
        case Phase::AbortFlip: return "abort-flip";
        case Phase::AbortBurn: return "abort-burn";
        case Phase::AbortCoast: return "abort-coast";
        case Phase::Done: return "done";
    }
    return "?";
}

const char* to_string(Outcome o) {
    switch (o) {
        case Outcome::None: return "NONE";
        case Outcome::GateReached: return "GATE_REACHED";
        case Outcome::GateMissed: return "GATE_MISSED";
        case Outcome::AbortInZone: return "ABORT_IN_ZONE";
        case Outcome::AbortFailed: return "ABORT_FAILED";
        case Outcome::PropellantDepleted: return "PROPELLANT_DEPLETED";
        case Outcome::GroundImpact: return "GROUND_IMPACT";
        case Outcome::InvalidInput: return "INVALID_INPUT";
    }
    return "?";
}

Frames make_frames(const Site& s) {
    Frames f;
    const double lat = s.pad_latitude_deg * kDeg;
    f.pad = geodetic_to_ecef({lat, 0.0, 0.0});
    f.u = {std::cos(lat), 0.0, std::sin(lat)};
    f.e = {0.0, 1.0, 0.0};
    f.n = cross(f.u, f.e);
    const auto ground_below = [&](double e, double n) {
        const auto g = ecef_to_geodetic(f.pad + f.e * e + f.n * n);
        return Geodetic{g.lat, g.lon, 0.0};
    };
    const auto axes = [](const Geodetic& g, Vec3& e, Vec3& n, Vec3& u) {
        u = {std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
        e = {-std::sin(g.lon), std::cos(g.lon), 0.0};
        n = cross(u, e);
    };
    const Geodetic tg = s.downrange() ? Geodetic{s.site_lat_deg * kDeg, s.site_lon_deg * kDeg, 0.0}
                                      : ground_below(s.tower_e, s.tower_n);
    f.tower = geodetic_to_ecef(tg);
    axes(tg, f.te, f.tn, f.tu);
    f.gate = geodetic_to_ecef({tg.lat, tg.lon, s.gate_height});
    // Launch-site mode: the zone is below pad ENU (zone_e, zone_n). Downrange (P20-03): below the
    // SITE's local ENU offset (zone_e, zone_n).
    const Geodetic zg = s.downrange() ? [&] {
        const auto g = ecef_to_geodetic(f.tower + f.te * s.zone_e + f.tn * s.zone_n);
        return Geodetic{g.lat, g.lon, 0.0};
    }()
                                      : ground_below(s.zone_e, s.zone_n);
    f.zone = geodetic_to_ecef(zg);
    Vec3 zu;
    axes(zg, f.ze, f.zn, zu);
    return f;
}

Vec3 eci_to_ecef(const Vec3& r, double t) { return rot_z(r, -earth::kRotationRate * t); }
Vec3 ground_velocity_ecef(const Y& y, double t) { return ground_vel_ecef(y, t); }
Vec3 pad_enu(const Frames& f, const Vec3& r_ecef) {
    const Vec3 d = r_ecef - f.pad;
    return {dot(d, f.e), dot(d, f.n), dot(d, f.u)};
}

namespace {

Impact predict(Ctx& c, double t, Y y) {
    Impact imp;
    const Cmd coast{};
    const double t_limit = t + 2000.0;  // prediction horizon [s]
    while (t < t_limit) {
        // Sample every 0.5 s in the atmosphere (peaks, keep-out); 5 s steps above 100 km, where
        // there is no air (the integrator's accuracy does not depend on the step).
        const double tn = t + (height(y) > 100e3 ? 5.0 : 0.5);
        const Advance a = advance(c, coast, t, y, tn);
        const Atmo at = air(c.o.env, std::max(0.0, height(a.y)));
        const double vr = norm(v_air(c.o.env, a.y));
        imp.peak_q = std::max(imp.peak_q, 0.5 * at.rho * vr * vr);
        imp.peak_heat = std::max(imp.peak_heat, heat(c.b, at.rho, vr));
        imp.min_tower_distance = std::min(imp.min_tower_distance, tower_axis_distance(c.fr, ecef_of(y, t), ecef_of(a.y, a.t)));
        t = a.t;
        y = a.y;
        if (a.ground) {
            imp.found = true;
            imp.t = t;
            imp.ecef = ecef_of(y, t);
            const Vec3 enu = pad_enu(c.fr, imp.ecef);
            imp.pad_e = enu.x;
            imp.pad_n = enu.y;
            const Vec3 dz = imp.ecef - c.fr.zone;
            imp.zone_distance = std::hypot(dot(dz, c.fr.ze), dot(dz, c.fr.zn));
            imp.tower_distance = tower_axis_distance(c.fr, imp.ecef);
            return imp;
        }
    }
    return imp;
}

// The thrust direction (ECI) that moves the predicted impact toward target (pad ENU e, n): a
// Newton step through the finite-difference Jacobian of the impact point with respect to the
// inertial velocity (1 m/s perturbations) along the local east and north (P19-04), and also up
// when vertical steering is on (P19-11: the 2x3 system solved for the minimum-norm change).
struct Aim {
    Vec3 u;
    double error{kInf};
    Impact impact;
};

// An impact target: a ground point (ECEF) and its local horizontal axes; misses are measured in
// that plane (so a distant downrange site is not distorted by the pad's tangent plane).
struct Target {
    Vec3 p;
    Vec3 e;
    Vec3 n;
};
Target tower_target(const Frames& f) { return {f.tower, f.te, f.tn}; }
Target zone_target(const Frames& f) { return {f.zone, f.ze, f.zn}; }
std::pair<double, double> miss_en(const Target& tg, const Vec3& impact_ecef) {
    const Vec3 d = impact_ecef - tg.p;
    return {dot(d, tg.e), dot(d, tg.n)};
}

Aim aim_impact(Ctx& c, double t, const Y& y, const Target& tg) {
    Aim a;
    a.impact = predict(c, t, y);
    if (!a.impact.found) return a;
    const auto [m0e, m0n] = miss_en(tg, a.impact.ecef);
    a.error = std::hypot(m0e, m0n);
    const Vec3 r_ecef = ecef_of(y, t);
    const auto g = ecef_to_geodetic(r_ecef);
    const Vec3 up_ecef{std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
    const Vec3 east_ecef = normalized(Vec3{-std::sin(g.lon), std::cos(g.lon), 0.0});
    const Vec3 north_ecef = cross(up_ecef, east_ecef);
    const std::array<Vec3, 3> dirs{eci_dir(east_ecef, t), eci_dir(north_ecef, t), eci_dir(up_ecef, t)};
    std::array<std::array<double, 3>, 2> jac{};  // d(impact e, n) / d(v along dir k)
    const int n_dirs = c.g.boostback_vertical ? 3 : 2;
    for (int k = 0; k < n_dirs; ++k) {
        const auto kk = static_cast<std::size_t>(k);
        Y yp = y;
        yp[3] += dirs[kk].x;
        yp[4] += dirs[kk].y;
        yp[5] += dirs[kk].z;
        const Impact ip = predict(c, t, yp);
        if (!ip.found) return a;
        const auto [me, mn] = miss_en(tg, ip.ecef);
        jac[0][kk] = me - m0e;
        jac[1][kk] = mn - m0n;
    }
    const double ex = -m0e;
    const double ey = -m0n;
    // Minimum-norm solution of J dv = err over the first n directions: dv = J^T (J J^T)^-1 err
    // (for n = 2 this is the plain inverse).
    const auto solve = [&](int n, bool& ok) {
        double m00 = 0.0, m01 = 0.0, m11 = 0.0;
        for (int k = 0; k < n; ++k) {
            const auto kk = static_cast<std::size_t>(k);
            m00 += jac[0][kk] * jac[0][kk];
            m01 += jac[0][kk] * jac[1][kk];
            m11 += jac[1][kk] * jac[1][kk];
        }
        const double det = m00 * m11 - m01 * m01;
        ok = std::abs(det) >= 1e-12 * std::max(1.0, m00 * m11);
        Vec3 out{};
        if (!ok) return out;
        const double l0 = (m11 * ex - m01 * ey) / det;
        const double l1 = (-m01 * ex + m00 * ey) / det;
        for (int k = 0; k < n; ++k) {
            const auto kk = static_cast<std::size_t>(k);
            out = out + dirs[kk] * (jac[0][kk] * l0 + jac[1][kk] * l1);
        }
        return out;
    };
    bool ok = false;
    Vec3 dv = solve(n_dirs, ok);
    // P19-14: upward only. If the minimum-norm change points down, the constrained minimum-norm
    // solution (up component >= 0) lies on the boundary up = 0: the horizontal solution.
    if (n_dirs == 3 && (!ok || dot(dv, dirs[2]) < 0.0)) dv = solve(2, ok);
    if (!ok) return a;
    if (norm(dv) < 1e-15) return a;
    a.u = normalized(dv);
    return a;
}

double impact_error(Ctx& c, double t, const Y& y, const Target& tg) {
    const Impact i = predict(c, t, y);
    if (!i.found) return kInf;
    const auto [me, mn] = miss_en(tg, i.ecef);
    return std::hypot(me, mn);
}

struct Flight {
    double t{0.0};
    Y y{};
    Vec3 u;                      // attitude / thrust direction (ECI)
    Result r;
    bool keep{false};
    // As flown (sampled at the segment ends, every guidance step): peaks and the keep-out.
    double peak_q{0.0};
    double peak_heat{0.0};
    double min_tower{kInf};
};

void log_segment(Flight& fl, Phase ph, const Cmd& cmd, double t0, double t1) {
    if (fl.keep && t1 > t0) fl.r.commands.push_back({t0, t1, ph, cmd.u, cmd.fraction, cmd.accel});
}

// A fixed-command segment of the flight, logged; returns the advance (depletion / ground).
Advance seg(Ctx& c, Flight& fl, Phase ph, const Cmd& cmd, double t1) {
    const Advance a = advance(c, cmd, fl.t, fl.y, t1);
    log_segment(fl, ph, cmd, fl.t, a.t);
    fl.min_tower = std::min(fl.min_tower, tower_axis_distance(c.fr, ecef_of(fl.y, fl.t), ecef_of(a.y, a.t)));
    fl.t = a.t;
    fl.y = a.y;
    const Atmo at = air(c.o.env, std::max(0.0, height(a.y)));
    const double vr = norm(v_air(c.o.env, a.y));
    fl.peak_q = std::max(fl.peak_q, 0.5 * at.rho * vr * vr);
    fl.peak_heat = std::max(fl.peak_heat, heat(c.b, at.rho, vr));
    return a;
}

void add_burn(Flight& fl, const char* name, double t0, const Y& y0) {
    fl.r.burns.push_back({name, t0, fl.t, y0[6] - fl.y[6], fl.y[7] - y0[7]});
}

Vec3 retrograde_eci(const Environment& e, const Y& y) {
    const Vec3 vr = v_air(e, y);
    return normalized(vr * -1.0);
}

double max_turn(const Ctx& c) { return c.b.turn_rate_deg * kDeg * c.g.dt; }

// --- The landing burn: ZEM/ZEV in the tower frame ----------------------------------------------

struct LandingRun {
    bool flown{false};
    bool feasible{false};
    std::string why;
    double t_end{0.0};
    Y y_end{};
    Vec3 u_end;
    std::vector<GateCheck> gate;
    double propellant_used{0.0};
    double t_go{0.0};
    double tw_full{0.0};  // full landing thrust / weight at ignition
};

std::vector<GateCheck> gate_checks(Ctx& c, double t, const Y& y) {
    const Vec3 d = ecef_of(y, t) - c.fr.gate;
    const Vec3 w = ground_vel_ecef(y, t);
    const double he = std::hypot(dot(d, c.fr.te), dot(d, c.fr.tn));
    const double ve = dot(d, c.fr.tu);
    const double hs = std::hypot(dot(w, c.fr.te), dot(w, c.fr.tn));
    const double vs = dot(w, c.fr.tu);
    const auto mk = [](const char* n, double value, double limit) {
        return GateCheck{n, value, limit, limit - std::abs(value), std::abs(value) <= limit};
    };
    return {mk("horizontal position error [m]", he, c.tol.horizontal_position),
            mk("vertical position error [m]", ve, c.tol.vertical_position),
            mk("horizontal speed [m/s]", hs, c.tol.horizontal_speed),
            mk("vertical speed [m/s]", vs, c.tol.vertical_speed)};
}

LandingRun fly_landing(Ctx& c, Flight* fl, double t_ig, const Y& y_ig, const Vec3& u_ig) {
    LandingRun lr;
    const double m0 = y_ig[6];
    const Atmo a0 = air(c.o.env, std::max(0.0, height(y_ig)));
    const double f_full = c.b.mdot(c.b.landing_fraction) * kG0 * ascent::isp_at_pressure(c.b.isp_sl, c.b.isp_vac, a0.p);
    const double g_loc = norm(gravity(pos(y_ig)));
    lr.tw_full = f_full / (m0 * g_loc);
    // Time to go from the planning throttle: the ground speed removed at the planned net
    // deceleration (P19-05).
    const double a_plan = c.g.landing_plan_throttle * f_full / m0 - g_loc;
    if (a_plan <= 0.0) {
        char msg[200];
        std::snprintf(msg, sizeof msg,
                      "landing thrust too low: at the planning throttle %.2f it gives %.3f m/s^2 of net deceleration "
                      "(full thrust / weight %.3f)",
                      c.g.landing_plan_throttle, a_plan, lr.tw_full);
        lr.why = msg;
        return lr;
    }
    const double T0 = norm(ground_vel_ecef(y_ig, t_ig)) / a_plan;
    lr.t_go = T0;
    const double t_end = t_ig + T0;
    double t = t_ig;
    Y y = y_ig;
    Vec3 u = u_ig;
    lr.flown = true;
    while (t < t_end - 1e-12) {
        const double tn = std::min(t + c.g.dt, t_end);
        const double tgo = t_end - t;
        // Command in the tower frame (flat, local effective gravity; feedback corrects the rest).
        const Vec3 d = ecef_of(y, t) - c.fr.gate;
        const Vec3 w = ground_vel_ecef(y, t);
        const Vec3 p{dot(d, c.fr.te), dot(d, c.fr.tn), dot(d, c.fr.tu)};
        const Vec3 v{dot(w, c.fr.te), dot(w, c.fr.tn), dot(w, c.fr.tu)};
        const Vec3 r_ecef = ecef_of(y, t);
        const Vec3 g_eff_ecef = gravity(r_ecef) - cross(Vec3{0.0, 0.0, earth::kRotationRate}, omega_cross(r_ecef));
        const Vec3 gt{dot(g_eff_ecef, c.fr.te), dot(g_eff_ecef, c.fr.tn), dot(g_eff_ecef, c.fr.tu)};
        Vec3 acmd;
        if (tgo > 1e-6) {
            const Vec3 zem = (p + v * tgo + gt * (0.5 * tgo * tgo)) * -1.0;
            const Vec3 zev = (v + gt * tgo) * -1.0;
            acmd = zem * (6.0 / (tgo * tgo)) - zev * (2.0 / tgo);
        }
        Cmd cmd;
        cmd.fraction = c.b.landing_fraction;
        if (norm(acmd) > 1e-9) {
            const Vec3 want_ecef = c.fr.te * acmd.x + c.fr.tn * acmd.y + c.fr.tu * acmd.z;
            u = turn(u, eci_dir(normalized(want_ecef), t), max_turn(c));
            cmd.accel = norm(acmd);
        } else {
            cmd.accel = 0.0;  // throttle at its minimum
        }
        cmd.u = u;
        Advance a{};
        if (fl) {
            a = seg(c, *fl, Phase::LandingBurn, cmd, tn);
        } else {
            a = advance(c, cmd, t, y, tn);
        }
        t = a.t;
        y = a.y;
        if (a.depleted) {
            lr.why = "propellant ran out during the landing burn";
            break;
        }
        if (a.ground) {
            lr.why = "reached the ground before the gate time";
            break;
        }
    }
    lr.t_end = t;
    lr.y_end = y;
    lr.u_end = u;
    lr.propellant_used = m0 - y[6];
    if (!lr.why.empty()) return lr;
    lr.gate = gate_checks(c, t, y);
    lr.feasible = std::all_of(lr.gate.begin(), lr.gate.end(), [](const GateCheck& g) { return g.pass; });
    if (!lr.feasible) {
        for (const auto& g : lr.gate) {
            if (!g.pass) lr.why += (lr.why.empty() ? "" : "; ") + g.name + " = " + std::to_string(g.value);
        }
    }
    return lr;
}

// Landing plan (P19-05): ignition times on a grid from the descent state; each predicted by
// flying the guided burn; the feasible one leaving the most propellant.
struct Plan {
    bool feasible{false};
    double t_ig{0.0};
    LandingRun best;
    std::string why;
    double tw_full{0.0};
};

Plan plan_landing(Ctx& c, double t0, const Y& y0, const Vec3& u0) {
    Plan pl;
    const Cmd coast{};
    double t = t0;
    Y y = y0;
    LandingRun closest;
    double closest_score = -kInf;
    for (int i = 0; i < 4000; ++i) {
        if (height(y) < c.site.gate_height) break;
        const Vec3 u = retrograde_eci(c.o.env, y);
        (void)u0;
        LandingRun lr = fly_landing(c, nullptr, t, y, u);
        pl.tw_full = lr.tw_full;
        if (lr.feasible) {
            if (!pl.feasible || lr.y_end[6] > pl.best.y_end[6]) {
                pl.feasible = true;
                pl.t_ig = t;
                pl.best = lr;
            }
        } else {
            // Keep the attempt closest to the gate (for an honest reason when none is feasible).
            double score = -kInf;
            if (!lr.gate.empty()) {
                score = 0.0;
                for (const auto& g : lr.gate) score += std::min(0.0, g.margin);
            }
            if (score > closest_score) {
                closest_score = score;
                closest = lr;
            }
        }
        const Advance a = advance(c, coast, t, y, t + c.g.ignition_grid);
        t = a.t;
        y = a.y;
        if (a.ground) break;
    }
    if (!pl.feasible) {
        pl.why = "no feasible landing ignition: " + (closest.why.empty() ? std::string("no candidate reached the gate") : closest.why);
        if (closest.why.empty() && pl.tw_full > 0.0 && pl.tw_full < 1.0) {
            pl.why += " (landing thrust / weight " + std::to_string(pl.tw_full) + " < 1)";
        }
    }
    return pl;
}

// --- The flight -----------------------------------------------------------------------------

Result fly(Ctx& c, double t0, const Y& y0, const Vec3& u0, Phase start, bool allow_abort, bool keep);

// P19-01: can the remaining guided flight from here reach the approach gate? The prediction is
// recorded in the result.
std::pair<bool, std::string> predict_gate(Ctx& c, Result& into, double t, const Y& y, const Vec3& u, Phase from) {
    const Result r = fly(c, t, y, u, from, false, false);
    Predicted& p = into.predicted;
    p.evaluated = true;
    p.from = from;
    p.t = t;
    p.outcome = r.outcome;
    p.reason = r.reason;
    p.burns = r.burns;
    p.gate = r.gate;
    p.propellant_used = y[6] - r.y_end[6];
    p.propellant_left = r.propellant_left;
    p.min_landing_tw = r.min_landing_tw;
    p.peak_q = r.peak_q;
    p.peak_heat = r.peak_heat;
    if (r.outcome == Outcome::GateReached) return {true, ""};
    return {false, std::string(to_string(r.outcome)) + (r.reason.empty() ? "" : ": " + r.reason)};
}

void finish_impact(Ctx& c, Flight& fl) {
    fl.r.impact.found = true;
    fl.r.impact.t = fl.t;
    fl.r.impact.ecef = ecef_of(fl.y, fl.t);
    const Vec3 enu = pad_enu(c.fr, fl.r.impact.ecef);
    fl.r.impact.pad_e = enu.x;
    fl.r.impact.pad_n = enu.y;
    const Vec3 dz = fl.r.impact.ecef - c.fr.zone;
    fl.r.impact.zone_distance = std::hypot(dot(dz, c.fr.ze), dot(dz, c.fr.zn));
    fl.r.impact.tower_distance = tower_axis_distance(c.fr, fl.r.impact.ecef);
    fl.r.impact.peak_q = fl.peak_q;
    fl.r.impact.peak_heat = fl.peak_heat;
    fl.r.impact.min_tower_distance = fl.min_tower;
}

// Coast (attitude toward a direction) until the ground or a condition; tracks the keep-out.
// Returns true at the condition, false at the ground.
bool coast_until(Ctx& c, Flight& fl, Phase ph, const std::function<Vec3(const Y&)>& attitude,
                 const std::function<bool(double, const Y&)>& stop) {
    for (int i = 0; i < 200000; ++i) {
        if (stop && stop(fl.t, fl.y)) return true;
        fl.u = turn(fl.u, attitude(fl.y), max_turn(c));
        Cmd cmd;
        cmd.u = fl.u;
        const Advance a = seg(c, fl, ph, cmd, fl.t + c.g.dt);
        if (a.ground) return false;
    }
    throw std::runtime_error("recovery: coast did not end");
}

void abort_to_zone(Ctx& c, Flight& fl, Phase at, const std::string& why) {
    fl.r.reason = why;
    fl.r.abort_phase = at;
    fl.r.abort_time = fl.t;
    fl.r.abort_state = fl.y;
    const Target ztg = zone_target(c.fr);
    const double accept = c.g.abort_margin * c.site.zone_radius;
    // The keep-out applies to the abort trajectory (from the decision on): track it separately
    // from the flight before (which, flying to the tower, approaches it by design).
    const double min_before = fl.min_tower;
    fl.min_tower = tower_axis_distance(c.fr, ecef_of(fl.y, fl.t));
    const auto abort_min = [&]() {
        const double m = fl.min_tower;
        fl.min_tower = std::min(min_before, m);
        return m;
    };
    Impact predicted = predict(c, fl.t, fl.y);
    const bool have_prop = fl.y[6] > c.b.dry + 1e-6;
    if (have_prop && predicted.found && predicted.zone_distance > accept) {
        // Flip toward the aim direction, then burn until the predicted impact is within the margin.
        bool burning = false;
        double t_burn = 0.0;
        Y y_burn{};
        double prev = predicted.zone_distance;
        for (int i = 0; i < 100000; ++i) {
            const Aim aim = aim_impact(c, fl.t, fl.y, ztg);
            if (!aim.impact.found || norm(aim.u) < 0.5) break;
            const double zd = aim.impact.zone_distance;
            if (zd <= accept || (burning && zd > prev)) break;
            prev = zd;
            fl.u = turn(fl.u, aim.u, max_turn(c));
            Cmd cmd;
            cmd.u = fl.u;
            if (!burning && angle(fl.u, aim.u) <= c.g.flip_tolerance_deg * kDeg) {
                burning = true;
                t_burn = fl.t;
                y_burn = fl.y;
            }
            cmd.fraction = burning ? c.b.boostback_fraction : 0.0;
            const Advance a = seg(c, fl, burning ? Phase::AbortBurn : Phase::AbortFlip, cmd, fl.t + c.g.dt);
            if (a.ground) {
                if (burning) add_burn(fl, "abort", t_burn, y_burn);
                finish_impact(c, fl);
                fl.r.impact.min_tower_distance = abort_min();
                fl.r.outcome = Outcome::AbortFailed;
                fl.r.reason += " | reached the ground during the abort manoeuvre";
                return;
            }
            if (a.depleted) break;
        }
        if (burning) add_burn(fl, "abort", t_burn, y_burn);
        predicted = predict(c, fl.t, fl.y);
    }
    // Ballistic to the ground, engines first.
    const double pred_min_tower = predicted.min_tower_distance;
    coast_until(c, fl, Phase::AbortCoast, [&c](const Y& y) { return retrograde_eci(c.o.env, y); }, nullptr);
    finish_impact(c, fl);
    const double min_tower = abort_min();
    fl.r.impact.min_tower_distance = min_tower;
    const bool pred_in = predicted.found && predicted.zone_distance <= c.site.zone_radius;
    const bool act_in = fl.r.impact.zone_distance <= c.site.zone_radius;
    const bool clear = min_tower >= c.site.keepout_radius && pred_min_tower >= c.site.keepout_radius;
    fl.r.outcome = pred_in && act_in && clear ? Outcome::AbortInZone : Outcome::AbortFailed;
    char msg[300];
    std::snprintf(msg, sizeof msg,
                  " | abort: predicted impact %.0f m from the zone centre, actual %.0f m (radius %.0f m); closest to the "
                  "tower axis %.0f m predicted, %.0f m actual (keep-out %.0f m)",
                  predicted.zone_distance, fl.r.impact.zone_distance, c.site.zone_radius, pred_min_tower, min_tower,
                  c.site.keepout_radius);
    fl.r.reason += msg;
    // An abort in the zone is not a safe abort: say when the flight exceeded its load limits.
    if (fl.peak_q > c.lim.q_limit || fl.peak_heat > c.lim.heat_limit) {
        std::snprintf(msg, sizeof msg, "; LIMITS EXCEEDED in flight: peak q %.0f Pa (limit %.0f), peak heating %.3g W/m^2 (limit %.3g)",
                      fl.peak_q, c.lim.q_limit, fl.peak_heat, c.lim.heat_limit);
        fl.r.reason += msg;
    }
}

Result fly(Ctx& c, double t0, const Y& y0, const Vec3& u0, Phase start, bool allow_abort, bool keep) {
    Flight fl;
    fl.t = t0;
    fl.y = y0;
    fl.u = u0;
    fl.keep = keep;
    fl.r.analysis_only = !c.o.abort_enabled;
    fl.r.propellant_start = y0[6] - c.b.dry;
    const auto done = [&]() {
        fl.r.t_end = fl.t;
        fl.r.y_end = fl.y;
        fl.r.propellant_left = fl.y[6] - c.b.dry;
        fl.r.steps = c.steps;
        fl.r.peak_q = fl.peak_q;
        fl.r.peak_heat = fl.peak_heat;
        fl.r.min_tower_distance = fl.min_tower;
        return fl.r;
    };
    const auto abort_or_stop = [&](Phase at, const std::string& why, Outcome if_no_abort) {
        if (allow_abort) {
            abort_to_zone(c, fl, at, why);
        } else {
            fl.r.outcome = if_no_abort;
            fl.r.reason = why;
        }
        return done();
    };
    const auto fall = [&](const std::string& why) {
        coast_until(c, fl, Phase::Coast, [&c](const Y& y) { return retrograde_eci(c.o.env, y); }, nullptr);
        finish_impact(c, fl);
        return why;
    };
    const Target ttg = tower_target(c.fr);
    Phase ph = start;

    // Phase gate at separation (P19-01): is the whole guided return feasible from here?
    if (allow_abort && (ph == Phase::Flip || ph == Phase::Descent)) {
        const auto [ok, why] = predict_gate(c, fl.r, fl.t, fl.y, fl.u, ph);
        if (!ok) return abort_or_stop(ph, std::string(ph == Phase::Flip ? "separation" : "descent start") + ": predicted " + why,
                                      Outcome::GateMissed);
    }

    // B1a/B1b: flip, then boostback to the predicted impact at the tower (P19-04).
    if (ph == Phase::Flip || ph == Phase::Boostback) {
        bool burning = false;
        double t_burn = 0.0;
        Y y_burn{};
        double prev = kInf;
        for (int i = 0; i < 100000; ++i) {
            const Aim aim = aim_impact(c, fl.t, fl.y, ttg);
            if (!aim.impact.found || norm(aim.u) < 0.5) {
                fl.r.outcome = Outcome::GroundImpact;
                fl.r.reason = "boostback: no impact prediction";
                return done();
            }
            // Cut off at the predicted error's minimum along the last step, or within tolerance.
            if (burning && (aim.error <= c.g.boostback_tolerance || aim.error > prev)) break;
            prev = aim.error;
            fl.u = turn(fl.u, aim.u, max_turn(c));
            if (!burning && angle(fl.u, aim.u) <= c.g.flip_tolerance_deg * kDeg) {
                burning = true;
                t_burn = fl.t;
                y_burn = fl.y;
            }
            Cmd cmd;
            cmd.u = fl.u;
            cmd.fraction = burning ? c.b.boostback_fraction : 0.0;
            // Refine the cutoff inside the step when the error would pass its minimum (golden section).
            if (burning) {
                const Advance a = advance(c, cmd, fl.t, fl.y, fl.t + c.g.dt);
                const double e_end = a.ground ? kInf : impact_error(c, a.t, a.y, ttg);
                if (!a.depleted && !a.ground && e_end > c.g.boostback_tolerance && e_end <= prev) {
                    seg(c, fl, Phase::Boostback, cmd, fl.t + c.g.dt);
                    continue;
                }
                if (!a.depleted && !a.ground) {
                    // Minimum (or tolerance crossing) inside this step.
                    const double gr = (std::sqrt(5.0) - 1.0) / 2.0;
                    double lo = fl.t;
                    double hi = fl.t + c.g.dt;
                    const auto err_at = [&](double tt) {
                        const Y yy = integrate(c, cmd, fl.t, fl.y, tt).y;
                        return impact_error(c, tt, yy, ttg);
                    };
                    double x1 = hi - gr * (hi - lo);
                    double x2 = lo + gr * (hi - lo);
                    double f1 = err_at(x1);
                    double f2 = err_at(x2);
                    while (hi - lo > 1e-6) {
                        if (f1 < f2) {
                            hi = x2;
                            x2 = x1;
                            f2 = f1;
                            x1 = hi - gr * (hi - lo);
                            f1 = err_at(x1);
                        } else {
                            lo = x1;
                            x1 = x2;
                            f1 = f2;
                            x2 = lo + gr * (hi - lo);
                            f2 = err_at(x2);
                        }
                    }
                    seg(c, fl, Phase::Boostback, cmd, 0.5 * (lo + hi));
                    break;
                }
                // Depleted (or ground) within the step: fly to it.
                const Advance b = seg(c, fl, Phase::Boostback, cmd, fl.t + c.g.dt);
                if (b.depleted) {
                    add_burn(fl, "boostback", t_burn, y_burn);
                    fl.r.boostback_prediction = predict(c, fl.t, fl.y);
                    const std::string why = fall("propellant ran out during the boostback");
                    fl.r.outcome = Outcome::PropellantDepleted;
                    char msg[200];
                    std::snprintf(msg, sizeof msg,
                                  "%s; predicted impact %.1f km from the tower when it ran out; fell %.1f km from the tower",
                                  why.c_str(), fl.r.boostback_prediction.tower_distance / 1e3,
                                  fl.r.impact.tower_distance / 1e3);
                    fl.r.reason = msg;
                    return done();
                }
                add_burn(fl, "boostback", t_burn, y_burn);
                fl.r.outcome = Outcome::GroundImpact;
                fl.r.reason = "reached the ground during the boostback";
                finish_impact(c, fl);
                return done();
            }
            const Advance a = seg(c, fl, Phase::Flip, cmd, fl.t + c.g.dt);
            if (a.ground) {
                fl.r.outcome = Outcome::GroundImpact;
                fl.r.reason = "reached the ground during the flip";
                finish_impact(c, fl);
                return done();
            }
        }
        add_burn(fl, "boostback", t_burn, y_burn);
        fl.r.boostback_prediction = predict(c, fl.t, fl.y);
        ph = Phase::Coast;
        if (allow_abort) {  // phase gate: boostback complete (P19-01)
            const auto [ok, why] = predict_gate(c, fl.r, fl.t, fl.y, fl.u, Phase::Coast);
            if (!ok) return abort_or_stop(Phase::Coast, "boostback complete: predicted " + why, Outcome::GateMissed);
        }
    }

    // B1c: coast, engines first, to the entry interface.
    if (ph == Phase::Coast) {
        const bool at_ei = coast_until(c, fl, Phase::Coast, [&c](const Y& y) { return retrograde_eci(c.o.env, y); },
                                       [&](double, const Y& y) {
                                           const double vr_up = dot(vel(y) - omega_cross(pos(y)), normalized(pos(y)));
                                           return height(y) <= c.lim.entry_interface && vr_up < 0.0;
                                       });
        if (!at_ei) {
            finish_impact(c, fl);
            fl.r.outcome = Outcome::GroundImpact;
            fl.r.reason = "reached the ground before the entry interface";
            return done();
        }
        ph = Phase::EntryBurn;
        if (allow_abort) {  // phase gate: entry interface
            const auto [ok, why] = predict_gate(c, fl.r, fl.t, fl.y, fl.u, Phase::EntryBurn);
            if (!ok) return abort_or_stop(Phase::EntryBurn, "entry interface: predicted " + why, Outcome::GateMissed);
        }
    }

    // B2a: entry burn (P19-02 retrograde; P20-02 steered with the landing reserve protected).
    if (ph == Phase::EntryBurn) {
        EntryReport& er = fl.r.entry;
        const bool steer = c.g.entry_tilt_max_deg > 0.0;
        const auto over = [&](const Impact& i) { return i.peak_q > c.lim.q_limit || i.peak_heat > c.lim.heat_limit; };
        const auto miss_of = [&](const Impact& i) {
            if (!i.found) return kInf;
            const auto [me, mn] = miss_en(ttg, i.ecef);
            return std::hypot(me, mn);
        };
        const auto objectives_met = [&](const Impact& i) {
            return i.found && !over(i) && (!steer || miss_of(i) <= c.g.entry_miss_tolerance);
        };
        Impact pr = predict(c, fl.t, fl.y);
        er.t_start = fl.t;
        er.miss_start = miss_of(pr);
        const double m_start = fl.y[6];
        const auto close_report = [&](const char* status, const std::string& why) {
            er.status = status;
            er.reason = why;
            er.t_end = fl.t;
            er.miss_end = miss_of(pr);
            er.peak_q_end = pr.peak_q;
            er.peak_heat_end = pr.peak_heat;
            er.propellant_used = m_start - fl.y[6];
            er.y_end = fl.y;
        };
        if (objectives_met(pr)) {
            close_report("NOT_NEEDED", "");
        } else {
            bool burning = false;
            double t_burn = 0.0;
            Y y_burn{};
            double reserve = kInf;      // landing reserve [kg]; inf until computed / while infeasible
            bool land_ok = false;
            double next_reserve = fl.t;
            std::string stop;           // "" while burning
            for (int i = 0; i < 100000; ++i) {
                if (steer && fl.t >= next_reserve - 1e-12) {  // P20-02: every reserve_update seconds
                    const Plan pl = plan_landing(c, fl.t, fl.y, fl.u);
                    land_ok = pl.feasible;
                    reserve = land_ok ? pl.best.propellant_used : kInf;
                    next_reserve = fl.t + c.g.reserve_update;
                }
                const Vec3 retro = retrograde_eci(c.o.env, fl.y);
                Vec3 want = retro;
                if (steer && miss_of(pr) > c.g.entry_miss_tolerance) {
                    const Aim aim = aim_impact(c, fl.t, fl.y, ttg);
                    if (aim.impact.found && norm(aim.u) > 0.5) want = turn(retro, aim.u, c.g.entry_tilt_max_deg * kDeg);
                }
                // P20-05 (proposed): a retrograde burn that has turned the air-relative velocity upward
                // cannot lower the predicted peaks any more (the booster climbs and falls again).
                if (burning && steer && dot(v_air(c.o.env, fl.y), normalized(pos(fl.y))) > 0.0) {
                    stop = "REVERSED";
                    break;
                }
                if (burning) er.max_tilt_cmd_deg = std::max(er.max_tilt_cmd_deg, angle(want, retro) / kDeg);
                fl.u = turn(fl.u, want, max_turn(c));
                if (!burning && angle(fl.u, want) <= c.g.flip_tolerance_deg * kDeg) {
                    burning = true;
                    t_burn = fl.t;
                    y_burn = fl.y;
                }
                if (burning) er.max_tilt_deg = std::max(er.max_tilt_deg, angle(fl.u, retro) / kDeg);
                Cmd cmd;
                cmd.u = fl.u;
                cmd.fraction = burning ? c.b.entry_fraction : 0.0;
                double t_next = fl.t + c.g.dt;
                bool at_reserve = false;
                if (burning && steer && land_ok) {
                    const double floor_m = c.b.dry + reserve;
                    if (fl.y[6] <= floor_m + 1e-9) {
                        stop = "INFEASIBLE";
                        break;
                    }
                    const Y y1 = integrate(c, cmd, fl.t, fl.y, t_next).y;
                    if (y1[6] < floor_m) {  // never into the reserve: stop exactly at it
                        t_next = locate(c, cmd, fl.t, fl.y, t_next, y1, [floor_m](const Y& q) { return q[6] - floor_m; }).first;
                        at_reserve = true;
                    }
                }
                const Advance a = seg(c, fl, Phase::EntryBurn, cmd, t_next);
                if (a.ground) {
                    if (burning) add_burn(fl, "entry", t_burn, y_burn);
                    finish_impact(c, fl);
                    close_report("GROUND", "reached the ground during the entry burn");
                    fl.r.outcome = Outcome::GroundImpact;
                    fl.r.reason = "reached the ground during the entry burn";
                    return done();
                }
                if (a.depleted) {
                    add_burn(fl, "entry", t_burn, y_burn);
                    pr = predict(c, fl.t, fl.y);
                    close_report("DEPLETED", "propellant ran out during the entry burn");
                    fall("propellant ran out during the entry burn");
                    fl.r.outcome = Outcome::PropellantDepleted;
                    fl.r.reason = "propellant ran out during the entry burn";
                    return done();
                }
                pr = predict(c, fl.t, fl.y);
                if (objectives_met(pr)) {
                    stop = "COMPLETE";
                    break;
                }
                if (at_reserve) {
                    stop = "INFEASIBLE";
                    break;
                }
            }
            if (burning) add_burn(fl, "entry", t_burn, y_burn);
            er.reserve_end = steer && land_ok ? reserve : std::numeric_limits<double>::quiet_NaN();
            er.landing_feasible_end = land_ok;
            if (stop == "INFEASIBLE" || stop == "REVERSED") {
                char msg[360];
                std::snprintf(msg, sizeof msg,
                              "%s before the entry objectives: predicted miss %.0f m (tolerance %.0f m), peak q %.0f Pa "
                              "(limit %.0f), peak heating %.3g W/m^2 (limit %.3g)",
                              stop == "REVERSED" ? "the burn turned the air-relative velocity upward"
                                                 : ("landing reserve (" + std::to_string(static_cast<long>(reserve)) + " kg) reached").c_str(),
                              miss_of(pr), c.g.entry_miss_tolerance, pr.peak_q, c.lim.q_limit, pr.peak_heat, c.lim.heat_limit);
                close_report("INFEASIBLE", msg);
                return abort_or_stop(Phase::EntryBurn, std::string("entry burn infeasible: ") + msg, Outcome::GateMissed);
            }
            close_report(stop.empty() ? "COMPLETE" : stop.c_str(), "");
        }
        ph = Phase::Descent;
    }

    // B2b/B2c: descent, then the landing burn from the planned ignition (P19-05).
    if (ph == Phase::Descent) {
        const Plan pl = plan_landing(c, fl.t, fl.y, fl.u);
        fl.r.min_landing_tw = pl.tw_full;
        if (!pl.feasible) return abort_or_stop(Phase::Descent, "landing ignition: " + pl.why, Outcome::GateMissed);
        const bool reached = coast_until(c, fl, Phase::Descent, [&c](const Y& y) { return retrograde_eci(c.o.env, y); },
                                         [&](double t, const Y&) { return t >= pl.t_ig - 1e-9; });
        if (!reached) {
            finish_impact(c, fl);
            fl.r.outcome = Outcome::GroundImpact;
            fl.r.reason = "reached the ground before the landing ignition";
            return done();
        }
        // Exactly at the planned ignition (the coast steps of dt may overshoot the 0.5 s grid point).
        const Y y_ig = fl.y;
        fl.r.landing_ignition = fl.t;
        const LandingRun lr = fly_landing(c, &fl, fl.t, fl.y, fl.u);
        fl.r.burns.push_back({"landing", fl.r.landing_ignition, fl.t, y_ig[6] - fl.y[6], fl.y[7] - y_ig[7]});
        fl.r.landing_time_to_go = lr.t_go;
        fl.r.min_landing_tw = lr.tw_full;
        fl.u = lr.u_end;
        if (!lr.flown || !lr.why.empty() || lr.gate.empty()) {
            fl.r.gate = lr.gate;
            if (lr.why.find("ground") != std::string::npos) finish_impact(c, fl);
            fl.r.outcome = lr.why.find("propellant") != std::string::npos ? Outcome::PropellantDepleted
                           : lr.why.find("ground") != std::string::npos   ? Outcome::GroundImpact
                                                                          : Outcome::GateMissed;
            fl.r.reason = "landing burn: " + lr.why;
            return done();
        }
        fl.r.gate = lr.gate;
        fl.r.outcome = lr.feasible ? Outcome::GateReached : Outcome::GateMissed;
        if (!lr.feasible) fl.r.reason = "approach gate missed: " + lr.why;
        return done();
    }
    return done();
}

}  // namespace

Impact predict_impact(const Booster& b, const Site& site, const Options& o, double t, const Y& y) {
    b.validate();
    site.validate();
    const GateTolerance tol;
    const Limits lim;
    const Guidance g;
    Ctx c{b, site, tol, lim, g, o, make_frames(site), 0};
    return predict(c, t, y);
}

DownrangeSite downrange_site(const Booster& b, const Site& base, double uprange, const Options& o, double t,
                             const Y& y) {
    b.validate();
    if (!(uprange > 0.0)) throw std::invalid_argument("recovery: the uprange distance must be > 0");
    Options nominal = o;
    nominal.env = Environment{};  // the site comes from the nominal atmosphere, never a dispersed one
    Site s = base;
    s.site_lat_deg = std::numeric_limits<double>::quiet_NaN();
    s.site_lon_deg = std::numeric_limits<double>::quiet_NaN();
    s.zone_e = s.tower_e + base.keepout_radius + base.zone_radius + 1.0;  // any valid launch-site geometry for the prediction
    s.zone_n = s.tower_n;
    const GateTolerance tol;
    const Limits lim;
    const Guidance g;
    Ctx c{b, s, tol, lim, g, nominal, make_frames(s), 0};
    DownrangeSite out;
    // The impact and the ground velocity there, from one ballistic flight.
    Impact imp;
    Y yi{};
    {
        const Cmd coast{};
        double tt = t;
        Y yy = y;
        bool hit = false;
        while (tt < t + 2000.0) {
            const Advance a = advance(c, coast, tt, yy, tt + (height(yy) > 100e3 ? 5.0 : 0.5));
            tt = a.t;
            yy = a.y;
            if (a.ground) {
                hit = true;
                break;
            }
        }
        if (!hit) throw std::runtime_error("recovery: no natural impact within 2000 s of separation");
        imp = predict(c, t, y);
        yi = yy;
        imp.t = tt;
    }
    const auto gi = ecef_to_geodetic(ecef_of(yi, imp.t));
    out.natural = imp;
    const Vec3 up{std::cos(gi.lat) * std::cos(gi.lon), std::cos(gi.lat) * std::sin(gi.lon), std::sin(gi.lat)};
    const Vec3 east{-std::sin(gi.lon), std::cos(gi.lon), 0.0};
    const Vec3 north = cross(up, east);
    const Vec3 w = ground_vel_ecef(yi, imp.t);
    const double we = dot(w, east);
    const double wn = dot(w, north);
    const double wh = std::hypot(we, wn);
    if (wh < 1e-6) throw std::runtime_error("recovery: no horizontal ground velocity at the natural impact (uprange undefined)");
    out.track_azimuth_deg = std::atan2(we, wn) / kDeg;
    Site d = base;
    d.site_lat_deg = gi.lat / kDeg;
    d.site_lon_deg = gi.lon / kDeg;
    d.zone_e = -uprange * we / wh;  // P20-03: uprange, opposite the ground velocity at impact
    d.zone_n = -uprange * wn / wh;
    d.validate();
    out.site = d;
    return out;
}

DownrangeSite burned_site(const Booster& b, const Site& base, double uprange, const Limits& lim, const Guidance& g,
                          const Options& o, double t, const Y& y) {
    DownrangeSite nat = downrange_site(b, base, uprange, o, t, y);  // validates; the comparison baseline
    Options nominal = o;
    nominal.env = Environment{};
    nominal.abort_enabled = false;
    Guidance retro = g;
    retro.entry_tilt_max_deg = 0.0;  // the P19-02 retrograde burn: no steering, no reserve
    // Any site will do for this flight (the retrograde burn does not use it): the natural one.
    const GateTolerance tol;
    Ctx c{b, nat.site, tol, lim, retro, nominal, make_frames(nat.site), 0};
    const Vec3 u0 = normalized(v_air(nominal.env, y) * -1.0);
    const Result r = fly(c, t, y, u0, Phase::Coast, false, true);
    const EntryReport& e = r.entry;
    if (e.status == "NOT_FLOWN") throw std::runtime_error("recovery: the burned-site flight did not reach the entry burn (" + r.reason + ")");
    // Ballistic from the end of the entry burn (or from the entry interface when none was needed).
    double ti = 0.0;
    Y yi{};
    {
        const Cmd coast{};
        double tt = e.t_end;
        Y yy = e.y_end;
        bool hit = false;
        while (tt < e.t_end + 2000.0) {
            const Advance a = advance(c, coast, tt, yy, tt + 0.5);
            tt = a.t;
            yy = a.y;
            if (a.ground) {
                hit = true;
                break;
            }
        }
        if (!hit) throw std::runtime_error("recovery: no impact after the nominal entry burn");
        ti = tt;
        yi = yy;
    }
    const auto gi = ecef_to_geodetic(ecef_of(yi, ti));
    const Vec3 up{std::cos(gi.lat) * std::cos(gi.lon), std::cos(gi.lat) * std::sin(gi.lon), std::sin(gi.lat)};
    const Vec3 east{-std::sin(gi.lon), std::cos(gi.lon), 0.0};
    const Vec3 north = cross(up, east);
    const Vec3 w = ground_vel_ecef(yi, ti);
    const double we = dot(w, east);
    const double wn = dot(w, north);
    const double wh = std::hypot(we, wn);
    if (wh < 1e-6) throw std::runtime_error("recovery: no horizontal ground velocity at the burned impact (uprange undefined)");
    DownrangeSite out;
    out.burned = true;
    out.natural_impact = nat.natural;
    out.track_azimuth_deg = std::atan2(we, wn) / kDeg;
    Site d = base;
    d.site_lat_deg = gi.lat / kDeg;
    d.site_lon_deg = gi.lon / kDeg;
    d.zone_e = -uprange * we / wh;
    d.zone_n = -uprange * wn / wh;
    d.validate();
    out.site = d;
    out.natural.found = true;
    out.natural.t = ti;
    out.natural.ecef = ecef_of(yi, ti);
    out.entry_status = e.status;
    out.entry_propellant = e.propellant_used;
    out.entry_peak_q = e.peak_q_end;
    out.entry_peak_heat = e.peak_heat_end;
    out.entry_t_end = e.t_end;
    for (const auto& cmd : r.commands) {
        if (cmd.t_end <= e.t_end + 1e-12) out.commands.push_back(cmd);
    }
    // Natural impact -> burned site, in the natural impact's local ENU.
    const Frames fn = make_frames(nat.site);
    const Vec3 dn = out.natural.ecef - fn.tower;
    const double de = dot(dn, fn.te);
    const double dnn = dot(dn, fn.tn);
    out.from_natural_m = std::hypot(de, dnn);
    out.from_natural_azimuth_deg = std::atan2(de, dnn) / kDeg;
    return out;
}

Result fly_return(const Booster& b, const Site& site, const GateTolerance& tol, const Limits& lim, const Guidance& g,
                  const Options& o, double t0, const Y& y0, bool keep_commands, Phase start) {
    b.validate();
    site.validate();
    if (start != Phase::Flip && start != Phase::Coast && start != Phase::EntryBurn && start != Phase::Descent) {
        throw std::invalid_argument("recovery: the flight can start at flip, coast, entry-burn or descent");
    }
    Ctx c{b, site, tol, lim, g, o, make_frames(site), 0};
    // The booster's axis at separation is along the air-relative velocity (zero angle of attack):
    // the flip starts from there. Later starts are engines first.
    const Vec3 vr = normalized(vel(y0) - omega_cross(pos(y0)));
    const Vec3 u0 = start == Phase::Flip ? vr : vr * -1.0;
    return fly(c, t0, y0, u0, start, o.abort_enabled, keep_commands);
}

}  // namespace vtvl::orbit::recovery
