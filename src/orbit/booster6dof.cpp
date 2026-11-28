// booster6dof.cpp - see booster6dof.hpp (Phase RB, increment RB-a).
#include "orbit/booster6dof.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "orbit/ascent.hpp"
#include "orbit/frames.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::orbit::recovery6 {

using core::Quaternion;
using core::Vec3;

namespace {

constexpr double kG0 = recovery::kG0;
constexpr double kUssaR0 = 6356766.0;   // as recovery.cpp and ascent.cpp (USSA-1976 r0)

Vec3 gravity_j2(const Vec3& r) {
    const double rr = norm(r);
    const double k = earth::kRadius / rr;
    const double zr2 = (r.z / rr) * (r.z / rr);
    const double f = -earth::kMu / (rr * rr * rr);
    const double c = 1.5 * earth::kJ2 * k * k;
    return {f * r.x * (1.0 + c * (1.0 - 5.0 * zr2)), f * r.y * (1.0 + c * (1.0 - 5.0 * zr2)),
            f * r.z * (1.0 + c * (3.0 - 5.0 * zr2))};
}

Vec3 air_velocity(const recovery::Environment& e, const Vec3& r, const Vec3& v, const Geodetic& g) {
    Vec3 w = v - cross(Vec3{0.0, 0.0, earth::kRotationRate}, r);
    if (g.h < e.wind_ceiling && (e.wind_east != 0.0 || e.wind_north != 0.0)) {
        const Vec3 east{-std::sin(g.lon), std::cos(g.lon), 0.0};
        const Vec3 up{std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
        const Vec3 north = cross(up, east);
        w = w - e.wind_east * east - e.wind_north * north;
    }
    return w;
}

double thrust_n(const recovery::Booster& b, const Command& c, double m, double p) {
    if (c.fraction <= 0.0) return 0.0;
    const double isp = ascent::isp_at_pressure(b.isp_sl, b.isp_vac, p);
    const double available = c.fraction * b.liftoff_rated_thrust / (kG0 * b.isp_sl) * kG0 * isp;
    const double cap = b.max_accel_g * kG0 * m;
    const double throttle = std::clamp(std::min(c.accel, b.max_accel_g * kG0) * m / available, b.throttle_min, b.throttle_max);
    return std::min(throttle * available, cap);
}

Quaternion q_of(const X& x) { return {x[6], x[7], x[8], x[9]}; }

}  // namespace

double Table::at(double m) const {
    if (mach.empty() || mach.size() != value.size()) throw std::invalid_argument("booster6dof: table sizes differ or are empty");
    if (m <= mach.front()) return value.front();
    if (m >= mach.back()) return value.back();
    const auto it = std::upper_bound(mach.begin(), mach.end(), m);
    const std::size_t k = static_cast<std::size_t>(it - mach.begin());
    const double f = (m - mach[k - 1]) / (mach[k] - mach[k - 1]);
    return value[k - 1] + f * (value[k] - value[k - 1]);
}

void Body::validate(double radius) const {
    if (!(length > 2.0 * radius && x_cg_dry > 0.0 && x_cg_dry < length && propellant_density > 0.0)) {
        throw std::invalid_argument("booster6dof: need length > diameter, 0 < x_cg_dry < length, propellant density > 0");
    }
    for (const Table* t : {&ca, &cn_alpha, &x_cp}) {
        if (t->mach.empty() || t->mach.size() != t->value.size()) throw std::invalid_argument("booster6dof: bad table");
        for (std::size_t k = 1; k < t->mach.size(); ++k) {
            if (!(t->mach[k] > t->mach[k - 1])) throw std::invalid_argument("booster6dof: table Mach values must increase");
        }
    }
    for (const double v : x_cp.value) {
        if (!(v > 0.0 && v < length)) throw std::invalid_argument("booster6dof: x_cp must lie on the body");
    }
}

MassProperties mass_properties(const recovery::Booster& b, const Body& body, double mass) {
    const double R = 0.5 * b.diameter;
    const double mp = std::max(mass - b.dry, 0.0);
    const double h = std::min(mp / (body.propellant_density * std::numbers::pi * R * R), body.length);
    const double xp = 0.5 * h;
    MassProperties o;
    o.mass = b.dry + mp;
    o.x_cg = (b.dry * body.x_cg_dry + mp * xp) / o.mass;
    const double it_dry = b.dry * (0.5 * R * R + body.length * body.length / 12.0);   // thin shell
    const double it_p = mp * (0.25 * R * R + h * h / 12.0);                            // solid cylinder
    o.i_axial = b.dry * R * R + 0.5 * mp * R * R;
    o.i_trans = it_dry + b.dry * (body.x_cg_dry - o.x_cg) * (body.x_cg_dry - o.x_cg) + it_p + mp * (xp - o.x_cg) * (xp - o.x_cg);
    return o;
}

AeroLoad aero_load(const recovery::Booster& b, const Body& body, const MassProperties& mp, const Vec3& w_b, double rho,
                   double sound_speed) {
    AeroLoad o;
    const double V = norm(w_b);
    if (!(V > 0.0) || !(rho > 0.0)) return o;
    o.mach = V / sound_speed;
    o.qbar = 0.5 * rho * V * V;
    const double S = b.area();
    const Vec3 perp{0.0, w_b.y, w_b.z};
    const double wp = norm(perp);
    o.alpha = std::atan2(wp, std::abs(w_b.x));
    const double sx = w_b.x > 0.0 ? 1.0 : w_b.x < 0.0 ? -1.0 : 0.0;
    const Vec3 axial{-o.qbar * S * body.ca.at(o.mach) * sx, 0.0, 0.0};
    Vec3 normal{0.0, 0.0, 0.0};
    if (wp > 0.0) normal = (-o.qbar * S * body.cn_alpha.at(o.mach) * o.alpha / wp) * perp;
    o.force_b = axial + normal;
    o.moment_b = cross(Vec3{body.x_cp.at(o.mach) - mp.x_cg, 0.0, 0.0}, normal);
    return o;
}

Vec3 omega_dot(const MassProperties& mp, const Vec3& w, const Vec3& m_b) {
    const Vec3 h{mp.i_axial * w.x, mp.i_trans * w.y, mp.i_trans * w.z};
    const Vec3 rhs = m_b - cross(w, h);
    return {rhs.x / mp.i_axial, rhs.y / mp.i_trans, rhs.z / mp.i_trans};
}

Quaternion attitude_along(const Vec3& u_in) {
    const Vec3 u = normalized(u_in);
    const Vec3 ex{1.0, 0.0, 0.0};
    const double c = dot(ex, u);
    const Vec3 axis = cross(ex, u);
    const double s = norm(axis);
    if (s < 1e-12) return c > 0.0 ? Quaternion::identity() : Quaternion{0.0, 0.0, 0.0, 1.0};
    return core::from_axis_angle(axis / s, std::atan2(s, c));
}

X from_3dof(const recovery::Y& y, const Vec3& u) {
    const Quaternion q = attitude_along(u);
    return {y[0], y[1], y[2], y[3], y[4], y[5], q.w, q.x, q.y, q.z, 0.0, 0.0, 0.0, y[6], y[7]};
}

X rhs(const recovery::Booster& b, const Body& body, const recovery::Environment& env, const Command& c, Mode mode, const X& x) {
    const Vec3 r{x[0], x[1], x[2]};
    const Vec3 v{x[3], x[4], x[5]};
    const Quaternion q = q_of(x);
    const Vec3 w{x[10], x[11], x[12]};
    const double m = x[13];
    const Geodetic g = ecef_to_geodetic(r);   // latitude and height do not depend on the rotation
    const auto atm = world::ussa1976_state(g.h, kUssaR0);
    const double rho = atm.density_kg_m3 * env.density_scale;
    const double f = thrust_n(b, c, m, atm.pressure_pa);
    const double isp = ascent::isp_at_pressure(b.isp_sl, b.isp_vac, atm.pressure_pa);
    const Vec3 va = air_velocity(env, r, v, g);
    const MassProperties mp = mass_properties(b, body, m);
    Vec3 acc = gravity_j2(r);
    Quaternion qd{0.0, 0.0, 0.0, 0.0};
    Vec3 wd{0.0, 0.0, 0.0};
    if (mode == Mode::Ideal) {
        acc = acc + (f / m) * normalized(c.u);
        const double V = norm(va);
        if (rho > 0.0 && V > 0.0) acc = acc + (-0.5 * rho * V * body.ca.at(V / atm.speed_of_sound_m_s) * b.area() / m) * va;
    } else {
        const AeroLoad a = aero_load(b, body, mp, core::inverse_rotate(q, va), rho, atm.speed_of_sound_m_s);
        acc = acc + (1.0 / m) * core::rotate(q, Vec3{f, 0.0, 0.0} + a.force_b);
        qd = core::quaternion_derivative(q, w);
        wd = omega_dot(mp, w, a.moment_b);
    }
    return {v.x, v.y, v.z, acc.x, acc.y, acc.z, qd.w, qd.x, qd.y, qd.z, wd.x, wd.y, wd.z, f > 0.0 ? -f / (kG0 * isp) : 0.0, f / m};
}

X rk4(const recovery::Booster& b, const Body& body, const recovery::Environment& env, const Command& c, Mode mode, const X& x,
      double h) {
    auto add = [](const X& a, const X& d, double s) {
        X o;
        for (std::size_t i = 0; i < o.size(); ++i) o[i] = a[i] + s * d[i];
        return o;
    };
    const X k1 = rhs(b, body, env, c, mode, x);
    const X k2 = rhs(b, body, env, c, mode, add(x, k1, 0.5 * h));
    const X k3 = rhs(b, body, env, c, mode, add(x, k2, 0.5 * h));
    const X k4 = rhs(b, body, env, c, mode, add(x, k3, h));
    X o;
    for (std::size_t i = 0; i < o.size(); ++i) o[i] = x[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    const Quaternion q = core::normalized(q_of(o));
    o[6] = q.w;
    o[7] = q.x;
    o[8] = q.y;
    o[9] = q.z;
    return o;
}

Replay replay(const recovery::Booster& b, const Body& body, const recovery::Environment& env,
              const std::vector<recovery::Command>& commands, double t0, const recovery::Y& y0, double dt, Mode mode) {
    if (!(dt > 0.0)) throw std::invalid_argument("booster6dof: dt must be > 0");
    b.validate();
    body.validate(0.5 * b.diameter);
    Replay out;
    X x = from_3dof(y0, commands.empty() ? Vec3{1.0, 0.0, 0.0} : commands.front().u);
    double t = t0;
    out.samples.push_back({t, x});
    for (const auto& rc : commands) {
        if (std::abs(rc.t - t) > 1e-6 * std::max(1.0, std::abs(t))) {
            throw std::runtime_error("booster6dof: the command record is not contiguous at t = " + std::to_string(rc.t));
        }
        const Command c{rc.u, rc.fraction, rc.accel_cmd};
        if (mode == Mode::Ideal) {   // the attitude is the command (RB-08(a))
            const Quaternion q = attitude_along(rc.u);
            x[6] = q.w;
            x[7] = q.x;
            x[8] = q.y;
            x[9] = q.z;
        }
        const double span = rc.t_end - rc.t;
        const long n = std::max(1L, static_cast<long>(std::ceil(span / dt - 1e-9)));
        const double h = span / static_cast<double>(n);
        for (long k = 0; k < n; ++k) x = rk4(b, body, env, c, mode, x, h);
        out.steps += n;
        t = rc.t_end;
        out.samples.push_back({t, x});
    }
    return out;
}

}  // namespace vtvl::orbit::recovery6
