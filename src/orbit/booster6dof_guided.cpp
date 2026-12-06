// booster6dof_guided.cpp - see booster6dof_guided.hpp (Phase RB, increment RB-c).
#include "orbit/booster6dof_guided.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <numbers>
#include <stdexcept>

#include "orbit/ascent.hpp"
#include "orbit/constants.hpp"
#include "orbit/frames.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::orbit::recovery6 {

using core::Quaternion;
using core::Vec3;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kUssaR0 = 6356766.0;
// Sutton-Graves for air, as recovery.cpp (NASA TR R-376 Table II).
const double kSuttonGraves = 0.1112 / (2.0 * std::sqrt(101325.0));

struct Air {
    Geodetic g;
    double p{0.0};
    double rho{0.0};
    double a{0.0};
};
Air air(const recovery::Environment& env, const Vec3& r) {
    const Geodetic g = ecef_to_geodetic(r);   // latitude and height do not depend on the rotation
    const auto s = world::ussa1976_state(g.h, kUssaR0);
    return {g, s.pressure_pa, s.density_kg_m3 * env.density_scale, s.speed_of_sound_m_s};
}

recovery::Y y3(const X& x) { return {x[0], x[1], x[2], x[3], x[4], x[5], x[13], x[14]}; }
Vec3 pos(const X& x) { return {x[0], x[1], x[2]}; }
Vec3 vel(const X& x) { return {x[3], x[4], x[5]}; }
Vec3 body_x(const X& x) { return core::rotate(Quaternion{x[6], x[7], x[8], x[9]}, {1.0, 0.0, 0.0}); }
Vec3 rot_z(const Vec3& a, double th) {
    const double c = std::cos(th);
    const double s = std::sin(th);
    return {c * a.x - s * a.y, s * a.x + c * a.y, a.z};
}
double angle(const Vec3& a, const Vec3& b) { return std::atan2(norm(cross(a, b)), dot(a, b)); }

// Turn u toward want by at most max_angle (rotation about u x want).
Vec3 turn(const Vec3& u, const Vec3& want, double max_angle) {
    const double ang = angle(u, want);
    if (ang <= max_angle) return want;
    Vec3 axis = cross(u, want);
    if (norm(axis) < 1e-12) axis = cross(u, std::abs(u.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    axis = normalized(axis);
    return normalized(u * std::cos(max_angle) + cross(axis, u) * std::sin(max_angle) + axis * (dot(axis, u) * (1.0 - std::cos(max_angle))));
}

// The glide basis at a state: vhat along the air velocity, c horizontal across it, d in its vertical plane.
struct Basis {
    Vec3 vhat, d, c;
    bool ok{false};
};
Basis basis(const Vec3& va, const Vec3& r) {
    Basis o;
    if (norm(va) < 1e-6) return o;
    o.vhat = normalized(va);
    Vec3 c = cross(va, normalized(r));
    if (norm(c) < 1e-9) return o;
    o.c = normalized(c);
    o.d = normalized(cross(o.c, o.vhat));
    o.ok = true;
    return o;
}

// The body +x axis (base to top) for engines-first flight at the angle of attack (ad, ac): the normal
// force then points along ad d + ac c (booster6dof.hpp: it opposes the crossflow).
Vec3 glide_axis(const Vec3& va, const Vec3& r, double ad, double ac) {
    const Basis bs = basis(va, r);
    if (!bs.ok) return norm(va) > 0.0 ? -1.0 * normalized(va) : normalized(r);
    const double al = std::hypot(ad, ac);
    if (al < 1e-12) return -1.0 * bs.vhat;
    const Vec3 n = normalized(ad * bs.d + ac * bs.c);
    return -1.0 * normalized(std::cos(al) * bs.vhat + std::sin(al) * n);
}

struct Prediction {
    bool found{false};
    double t{0.0};
    double miss_e{0.0}, miss_n{0.0};
    double peak_q{0.0}, peak_heat{0.0};
    [[nodiscard]] double miss() const { return std::hypot(miss_e, miss_n); }
};

// Point-mass prediction to the ground with drag (CA) and lift (CN_alpha alpha along ad d + ac c).
Prediction predict(const recovery::Booster& b, const Body& body, const recovery::Environment& env, const recovery::Frames& fr,
                   double t, const X& x, double ad, double ac, double step, const Actuation* body_force = nullptr) {
    const double m = x[13];
    const Actuation act = body_force ? *body_force : Actuation{};
    const MassProperties mp = mass_properties(b, body, m);
    const double S = b.area();
    const double al = std::hypot(ad, ac);
    auto acc = [&](const Vec3& r, const Vec3& v) {
        const Air A = air(env, r);
        Vec3 a = detail::gravity_j2(r);
        const Vec3 va = detail::air_velocity(env, r, v, A.g);
        const double V = norm(va);
        if (A.rho > 0.0 && V > 0.0 && body_force != nullptr) {   // the 6-DoF force law (booster6dof.hpp) on the glide axis
            const double M = V / A.a;
            const double q = 0.5 * A.rho * V * V;
            const Vec3 xb = glide_axis(va, r, ad, ac);
            const double wx = dot(va, xb);
            const Vec3 wp = va - wx * xb;
            const double wpn = norm(wp);
            const double cross_angle = std::atan2(wpn, std::abs(wx));
            a = a + (-q * S * body.ca.at(M) * (wx > 0.0 ? 1.0 : wx < 0.0 ? -1.0 : 0.0) / m) * xb;
            if (wpn > 0.0) {
                // the normal force, plus the grid-fin force that trims its moment (fins at fin_x, the moment arm of the
                // normal force x_cp - x_cg): F_fin = -N (x_cp - x_cg) / (x_fin - x_cg)
                const double arm = act.fin_x - mp.x_cg;
                const double trim = std::abs(arm) > 1e-9 ? (body.x_cp.at(M) - mp.x_cg) / arm : 0.0;
                a = a + ((1.0 - trim) * -q * S * body.cn_alpha.at(M) * cross_angle / (m * wpn)) * wp;
            }
        } else if (A.rho > 0.0 && V > 0.0) {
            const double M = V / A.a;
            const double q = 0.5 * A.rho * V * V;
            a = a - (q * S * body.ca.at(M) / m) * normalized(va);
            if (al > 0.0) {
                const Basis bs = basis(va, r);
                if (bs.ok) a = a + (q * S * body.cn_alpha.at(M) * al / m) * normalized(ad * bs.d + ac * bs.c);
            }
        }
        return a;
    };
    Prediction o;
    Vec3 r = pos(x);
    Vec3 v = vel(x);
    double h_prev = air(env, r).g.h;
    for (int k = 0; k < 40000; ++k) {
        const Air A = air(env, r);
        const Vec3 va = detail::air_velocity(env, r, v, A.g);
        const double V = norm(va);
        o.peak_q = std::max(o.peak_q, 0.5 * A.rho * V * V);
        if (A.rho > 0.0) o.peak_heat = std::max(o.peak_heat, kSuttonGraves * std::sqrt(A.rho / b.nose_radius) * V * V * V);
        const Vec3 k1v = acc(r, v), k1r = v;
        const Vec3 k2v = acc(r + (0.5 * step) * k1r, v + (0.5 * step) * k1v), k2r = v + (0.5 * step) * k1v;
        const Vec3 k3v = acc(r + (0.5 * step) * k2r, v + (0.5 * step) * k2v), k3r = v + (0.5 * step) * k2v;
        const Vec3 k4v = acc(r + step * k3r, v + step * k3v), k4r = v + step * k3v;
        const Vec3 rn = r + (step / 6.0) * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
        const Vec3 vn = v + (step / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
        const double hn = air(env, rn).g.h;
        if (hn <= 0.0) {
            const double f = h_prev / (h_prev - hn);
            const Vec3 ri = r + f * (rn - r);
            o.t = t + f * step;
            const Vec3 d = recovery::eci_to_ecef(ri, o.t) - fr.tower;
            o.miss_e = dot(d, fr.te);
            o.miss_n = dot(d, fr.tn);
            o.found = true;
            return o;
        }
        r = rn;
        v = vn;
        h_prev = hn;
        t += step;
    }
    return o;
}

// S2c-A1: the impact if the entry burn continues retrograde (point mass, Ideal mode) until the coast prediction's
// peaks are within the limits, then coasts. Not found if the reserve is reached, the air velocity turns upward or
// 300 s pass.
Prediction predict_through_burn(const recovery::Booster& b, const Body& body, const recovery::Environment& env,
                                const recovery::Frames& fr, const recovery::Limits& lim, double t, X x, const EntryAim& aim,
                                double reserve_mass, double predictor_step) {
    const auto over = [&](const Prediction& q) { return !q.found || q.peak_q > lim.q_limit || q.peak_heat > lim.heat_limit; };
    double next_check = t;
    for (int k = 0; k < static_cast<int>(300.0 / aim.burn_step_s); ++k) {
        if (t >= next_check - 1e-9) {
            const Prediction q = predict(b, body, env, fr, t, x, 0.0, 0.0, predictor_step);
            if (!over(q)) return q;
            next_check = t + aim.check_s;
        }
        const Air A = air(env, pos(x));
        const Vec3 va = detail::air_velocity(env, pos(x), vel(x), A.g);
        if (dot(va, normalized(pos(x))) > 0.0 || x[13] <= reserve_mass) break;
        x = rk4(b, body, env, Command{-1.0 * normalized(va), b.entry_fraction, kInf}, Mode::Ideal, x, aim.burn_step_s);
        t += aim.burn_step_s;
    }
    return Prediction{};
}

std::vector<recovery::GateCheck> gate_checks(const recovery::Frames& fr, const recovery::GateTolerance& tol, double t, const X& x) {
    const Vec3 d = recovery::eci_to_ecef(pos(x), t) - fr.gate;
    const Vec3 w = recovery::ground_velocity_ecef(y3(x), t);
    const auto mk = [](const char* n, double value, double limit) {
        return recovery::GateCheck{n, value, limit, limit - std::abs(value), std::abs(value) <= limit};
    };
    return {mk("horizontal position error [m]", std::hypot(dot(d, fr.te), dot(d, fr.tn)), tol.horizontal_position),
            mk("vertical position error [m]", dot(d, fr.tu), tol.vertical_position),
            mk("horizontal speed [m/s]", std::hypot(dot(w, fr.te), dot(w, fr.tn)), tol.horizontal_speed),
            mk("vertical speed [m/s]", dot(w, fr.tu), tol.vertical_speed)};
}

// The gate's local vertical in ECI at time t.
Vec3 gate_up(const recovery::Frames& fr, double t) { return normalized(rot_z(fr.tu, earth::kRotationRate * t)); }

}  // namespace

// --- DC-3a stage 2c: the aimed entry burn ------------------------------------------------------------

void EntryAim::validate() const {
    if (!(tau_s > 0.0 && cap_deg >= 0.0 && cap_deg < 90.0 && probe_mps > 0.0 && burn_step_s > 0.0 && check_s >= burn_step_s)) {
        throw std::invalid_argument("entry aim: tau, the probe and the steps must be > 0, check >= step, the cap in [0, 90) deg");
    }
}

EntryAimCommand entry_aim_command(const EntryAim& a, double miss_e, double miss_n, const double J[2][2], const Vec3& retro,
                                  const Vec3& d, const Vec3& c, double thrust_accel) {
    EntryAimCommand o{retro, 0.0};
    const double det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
    if (std::abs(det) < 1e-12 || !(thrust_accel > 0.0)) return o;
    const double dvd = -(J[1][1] * miss_e - J[0][1] * miss_n) / det;   // along d, c [m/s]
    const double dvc = -(-J[1][0] * miss_e + J[0][0] * miss_n) / det;
    const Vec3 side = (d * dvd + c * dvc) * (1.0 / a.tau_s);
    const double s = norm(side);
    if (!(s > 0.0)) return o;
    const double tilt = std::min(std::atan(s / thrust_accel), a.cap_deg * kDeg);
    o.u = normalized(retro * std::cos(tilt) + normalized(side) * std::sin(tilt));
    o.tilt_deg = tilt / kDeg;
    return o;
}

// --- DC-3a stage 2: the planned landing burn ---------------------------------------------------------

LandingPlan::Point LandingPlan::at(double time) const {
    if (time <= t.front()) return {r.front(), v.front(), F.front(), m.front()};
    if (time >= t.back()) return {r.back(), v.back(), F.back(), m.back()};
    const auto it = std::upper_bound(t.begin(), t.end(), time);
    const auto k = static_cast<std::size_t>(it - t.begin()) - 1;
    const double s = (time - t[k]) / (t[k + 1] - t[k]);
    const auto lerp = [s](const Vec3& a, const Vec3& b) { return a * (1.0 - s) + b * s; };
    return {lerp(r[k], r[k + 1]), lerp(v[k], v[k + 1]), lerp(F[k], F[k + 1]), m[k] * (1.0 - s) + m[k + 1] * s};
}

void LandingPlan::validate() const {
    const std::size_t n = t.size();
    if (n < 2 || r.size() != n || v.size() != n || F.size() != n || m.size() != n) {
        throw std::invalid_argument("landing plan: need at least two nodes, every column the same length");
    }
    for (std::size_t k = 0; k < n; ++k) {
        if (!std::isfinite(t[k]) || !(m[k] > 0.0) || !std::isfinite(norm(r[k]) + norm(v[k]) + norm(F[k]))) {
            throw std::invalid_argument("landing plan: non-finite value or mass <= 0");
        }
        if (k > 0 && !(t[k] > t[k - 1])) throw std::invalid_argument("landing plan: times must increase");
    }
    if (!(wp >= 0.0 && zeta >= 0.0 && cone_deg > 0.0 && cone_deg < 90.0)) {
        throw std::invalid_argument("landing plan: gains must be >= 0 and the cone in (0, 90) deg");
    }
}

LandingPlan read_landing_plan(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::invalid_argument("landing plan: cannot open " + path);
    LandingPlan p;
    std::string line;
    std::getline(f, line);   // header
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string cell;
        std::vector<double> c;
        while (std::getline(ss, cell, ',')) c.push_back(std::stod(cell));
        if (c.size() != 11) throw std::invalid_argument("landing plan: each row needs 11 values (t,x,y,z,vx,vy,vz,m,Fx,Fy,Fz)");
        p.t.push_back(c[0]);
        p.r.push_back({c[1], c[2], c[3]});
        p.v.push_back({c[4], c[5], c[6]});
        p.m.push_back(c[7]);
        p.F.push_back({c[8], c[9], c[10]});
    }
    p.validate();
    return p;
}

PlanCommand track(const LandingPlan& p, double t, double t_ff, const Vec3& r, const Vec3& v, const Vec3& up, const Vec3& u_prev,
                  double max_turn) {
    const auto q = p.at(t);
    const auto f = p.at(t_ff);
    const Vec3 dr = q.r - r;
    const Vec3 dv = q.v - v;
    const Vec3 a = f.F * (1.0 / f.m) + dr * (p.wp * p.wp) + dv * (2.0 * p.zeta * p.wp);
    PlanCommand c;
    c.position_error = norm(dr);
    c.velocity_error = norm(dv);
    c.accel = norm(a);
    Vec3 want = c.accel > 1e-9 ? normalized(a) : u_prev;
    const double cone = p.cone_deg * kDeg;
    if (angle(want, up) > cone) {
        c.cone_limited = true;
        Vec3 side = want - up * dot(want, up);
        if (norm(side) < 1e-12) side = cross(up, std::abs(up.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
        want = normalized(up * std::cos(cone) + normalized(side) * std::sin(cone));
    }
    c.u = turn(u_prev, want, max_turn);
    return c;
}

PlanFlight fly_plan_ideal(const recovery::Booster& b, const Body& body, const recovery::Environment& env, const recovery::Site& site,
                          const recovery::GateTolerance& tol, const LandingPlan& plan, const recovery::Y& y0, double h) {
    plan.validate();
    if (!(h > 0.0)) throw std::invalid_argument("fly_plan_ideal: step must be > 0");
    const recovery::Frames fr = recovery::make_frames(site);
    const double t0 = plan.t.front();
    const double t1 = plan.t.back();
    X x = from_3dof(y0, normalized(plan.F.front()));
    Vec3 u = normalized(plan.F.front());
    PlanFlight out;
    double t = t0;
    while (t < t1 - 1e-9) {
        const double hh = std::min(h, t1 - t);
        const auto c = track(plan, t, t + 0.5 * hh, pos(x), vel(x), gate_up(fr, t), u, b.turn_rate_deg * kDeg * hh);
        u = c.u;
        out.max_position_error = std::max(out.max_position_error, c.position_error);
        out.max_velocity_error = std::max(out.max_velocity_error, c.velocity_error);
        x = rk4(b, body, env, Command{u, b.landing_fraction, c.accel}, Mode::Ideal, x, hh);
        t += hh;
    }
    out.t_end = t;
    out.x_end = x;
    out.gate = gate_checks(fr, tol, t, x);
    return out;
}

void Glide::validate() const {
    if (!(alpha_max_deg >= 0.0 && alpha_max_deg < 45.0 && trim_fraction > 0.0 && trim_fraction <= 1.0 && update_s > 0.0 &&
          predictor_step_s > 0.0 && probe_deg > 0.0)) {
        throw std::invalid_argument("booster6dof: glide values out of range");
    }
}

bool GuidedResult::feasible() const {
    return outcome == recovery::Outcome::GateReached && (entry_status == "COMPLETE" || entry_status == "NOT_NEEDED");
}

GuidedResult fly_guided(const recovery::Booster& b, const Body& body, const Actuation& act_in, const Glide& glide,
                        const recovery::Site& site, const recovery::GateTolerance& tol, const recovery::Limits& lim,
                        const recovery::Guidance& g, const recovery::Options& o, double t0, const recovery::Y& y0, bool launch_site,
                        const LandingPlan* plan, const EntryAim* aim) {
    b.validate();
    body.validate(0.5 * b.diameter);
    act_in.validate();
    Actuation act = act_in;   // G-A2: the guided flight's controller cancels the modelled aerodynamic moment
    if (glide.aero_feedforward) act.aero_feedforward = true;
    glide.validate();
    if (plan) plan->validate();
    if (aim) aim->validate();
    const recovery::Frames fr = recovery::make_frames(site);
    recovery::Options po = o;
    po.abort_enabled = false;   // the planner is used for its plan, not for its abort verdicts
    GuidedResult R;
    R.propellant_start = y0[6] - b.dry;
    const recovery::Environment& env = o.env;
    const double hc = act.control_period;
    double t = t0;
    Inputs in;
    double sum_sq = 0.0;
    double next_sample = t0;

    // Initial attitude: engines first (downrange) or the first planned command (launch site).
    std::vector<recovery::Command> prefix;
    if (launch_site) {
        const auto pr = recovery::fly_return(b, site, tol, lim, g, po, t0, y0, true, recovery::Phase::Flip);
        ++R.planner_calls;
        for (const auto& c : pr.commands) {
            if (c.phase != recovery::Phase::Flip && c.phase != recovery::Phase::Boostback) break;
            prefix.push_back(c);
        }
    }
    const Air A0 = air(env, {y0[0], y0[1], y0[2]});
    const Vec3 va0 = detail::air_velocity(env, {y0[0], y0[1], y0[2]}, {y0[3], y0[4], y0[5]}, A0.g);
    X x = from_3dof(y0, prefix.empty() ? -1.0 * va0 : prefix.front().u);

    // One control period with the command c and the attitude target u_cmd. 0: fine; 1: out of
    // propellant during a burn; 2: on the ground.
    auto step = [&](const Command& c_in, const Vec3& u_cmd, double h) {
        Command c = c_in;
        if (c.fraction > 0.0 && x[13] <= b.dry + 1e-6) return 1;
        in = control_step(b, body, act, env, c, normalized(u_cmd), x, in, h, true, R.control, sum_sq);
        x = detail::rk4_inputs(b, body, act, env, c, in, x, h);
        t += h;
        const int depleted = x[13] < b.dry ? 1 : 0;
        if (depleted) x[13] = b.dry;   // within one control period (documented)
        const Air A = air(env, pos(x));
        const Vec3 va = detail::air_velocity(env, pos(x), vel(x), A.g);
        const double V = norm(va);
        R.peak_q = std::max(R.peak_q, 0.5 * A.rho * V * V);
        if (A.rho > 0.0) R.peak_heat = std::max(R.peak_heat, kSuttonGraves * std::sqrt(A.rho / b.nose_radius) * V * V * V);
        if (t >= next_sample - 1e-9) {
            R.samples.push_back({t, x});
            next_sample = t + 0.5;
        }
        if (A.g.h <= 0.0) return 2;
        return c.fraction > 0.0 && depleted ? 1 : 0;
    };
    auto finish = [&](recovery::Outcome out, const std::string& why) {
        R.outcome = out;
        R.reason = why;
        R.t_end = t;
        R.x_end = x;
        R.propellant_left = x[13] - b.dry;
        R.control.rms_error_deg = R.control.control_steps ? std::sqrt(sum_sq / static_cast<double>(R.control.control_steps)) : 0.0;
        if (R.samples.empty() || R.samples.back().t < t) R.samples.push_back({t, x});
        if (out == recovery::Outcome::GroundImpact || out == recovery::Outcome::PropellantDepleted) {
            const Vec3 d = recovery::eci_to_ecef(pos(x), t) - fr.tower;
            R.impact_distance_m = std::hypot(dot(d, fr.te), dot(d, fr.tn));
        }
        return R;
    };
    auto fall = [&](const std::string& why) {   // ballistic to the ground, engines first
        for (int k = 0; k < 2000000; ++k) {
            const Air A = air(env, pos(x));
            const Command c{{1.0, 0.0, 0.0}, 0.0, 0.0};
            if (step(c, -1.0 * detail::air_velocity(env, pos(x), vel(x), A.g), hc) == 2) break;
        }
        return finish(recovery::Outcome::PropellantDepleted, why);
    };

    // 0. Launch site: flip and boostback as planned by the approved 3-DoF guidance, tracked.
    for (const auto& c3 : prefix) {
        const Command c{c3.u, c3.fraction, c3.accel_cmd};
        const double span = c3.t_end - c3.t;
        const long n = std::max(1L, static_cast<long>(std::ceil(span / hc - 1e-9)));
        for (long k = 0; k < n; ++k) {
            const int ev = step(c, c3.u, span / static_cast<double>(n));
            if (ev == 1) return fall("propellant ran out during the boostback");
            if (ev == 2) return finish(recovery::Outcome::GroundImpact, "reached the ground during the boostback");
        }
    }

    // 1. Coast, engines first, to the entry interface (descending).
    const Command coast{{1.0, 0.0, 0.0}, 0.0, 0.0};
    for (int k = 0; k < 10000000; ++k) {
        const Air A = air(env, pos(x));
        const Vec3 va = detail::air_velocity(env, pos(x), vel(x), A.g);
        if (A.g.h <= lim.entry_interface && dot(vel(x), normalized(pos(x))) < 0.0) break;
        if (step(coast, -1.0 * va, hc) == 2) return finish(recovery::Outcome::GroundImpact, "reached the ground during the coast");
    }

    // 2. Entry burn (P19-02 objectives), the landing reserve protected.
    {
        const auto over = [&](const Prediction& p) { return !p.found || p.peak_q > lim.q_limit || p.peak_heat > lim.heat_limit; };
        Prediction p = predict(b, body, env, fr, t, x, 0.0, 0.0, glide.predictor_step_s);
        const double m_start = x[13];
        if (!over(p)) {
            R.entry_status = "NOT_NEEDED";
        } else {
            bool burning = false;
            Vec3 aim_dir{0.0, 0.0, 0.0};   // S2c: the steering, as an offset from retrograde
            double reserve = kInf;
            double next_reserve = t;
            double next_pred = t;
            R.entry_status = "";
            for (int k = 0; k < 10000000 && R.entry_status.empty(); ++k) {
                if (t >= next_reserve - 1e-9) {
                    const auto pl = recovery::fly_return(b, site, tol, lim, g, po, t, y3(x), false, recovery::Phase::Descent);
                    ++R.planner_calls;
                    // When the planner finds no landing from here, the S-05 sizing landing reserve is kept
                    // (400 m/s ideal at sea-level Isp from the dry mass; expansion_sized.toml).
                    reserve = b.dry * std::expm1(400.0 / (b.isp_sl * recovery::kG0));
                    for (const auto& bu : pl.burns) {
                        if (bu.name == "landing" && pl.outcome == recovery::Outcome::GateReached) reserve = bu.propellant;
                    }
                    next_reserve = t + g.reserve_update;
                }
                if (t >= next_pred - 1e-9) {
                    p = predict(b, body, env, fr, t, x, 0.0, 0.0, glide.predictor_step_s);
                    next_pred = t + g.dt;
                    if (!over(p)) {
                        R.entry_status = "COMPLETE";
                        break;
                    }
                    if (aim) {   // S2c-02: the miss and its sensitivity to the velocity along the lift axes
                        const Air Aa = air(env, pos(x));
                        const Basis bs = basis(detail::air_velocity(env, pos(x), vel(x), Aa.g), pos(x));
                        const double res_m = b.dry + (std::isfinite(reserve) ? reserve : 0.0);
                        const Prediction pb = predict_through_burn(b, body, env, fr, lim, t, x, *aim, res_m, glide.predictor_step_s);
                        if (!R.entry_aim_used) R.entry_miss_start_m = pb.found ? pb.miss() : -1.0;
                        R.entry_aim_used = true;
                        aim_dir = Vec3{0.0, 0.0, 0.0};
                        if (bs.ok && pb.found) {
                            double J[2][2];
                            bool okj = true;
                            const Vec3 ax[2] = {bs.d, bs.c};
                            for (int j = 0; j < 2 && okj; ++j) {
                                X xp = x;
                                xp[3] += ax[j].x * aim->probe_mps;
                                xp[4] += ax[j].y * aim->probe_mps;
                                xp[5] += ax[j].z * aim->probe_mps;
                                const Prediction pp = predict_through_burn(b, body, env, fr, lim, t, xp, *aim, res_m, glide.predictor_step_s);
                                okj = pp.found;
                                J[0][j] = (pp.miss_e - pb.miss_e) / aim->probe_mps;
                                J[1][j] = (pp.miss_n - pb.miss_n) / aim->probe_mps;
                            }
                            if (okj) {
                                const Vec3 retro0 = -1.0 * normalized(detail::air_velocity(env, pos(x), vel(x), Aa.g));
                                const double f = detail::thrust_n(b, Command{retro0, b.entry_fraction, kInf}, x[13], Aa.p);
                                const auto ac = entry_aim_command(*aim, pb.miss_e, pb.miss_n, J, retro0, bs.d, bs.c, f / x[13]);
                                aim_dir = ac.u - retro0;   // held as an offset from retrograde until the next update
                                if (burning) R.entry_aim_max_tilt_deg = std::max(R.entry_aim_max_tilt_deg, ac.tilt_deg);
                            }
                        }
                    }
                }
                const Air A = air(env, pos(x));
                const Vec3 va = detail::air_velocity(env, pos(x), vel(x), A.g);
                if (burning && dot(va, normalized(pos(x))) > 0.0) {
                    R.entry_status = "INFEASIBLE";
                    R.reason = "entry burn: the burn turned the air-relative velocity upward before the peaks were within the limits";
                    break;
                }
                if (burning && std::isfinite(reserve) && x[13] <= b.dry + reserve) {
                    R.entry_status = "INFEASIBLE";
                    R.reason = "entry burn: landing reserve reached before the predicted peaks were within the limits";
                    break;
                }
                const Vec3 retro = -1.0 * normalized(va);
                const Vec3 dir = aim ? normalized(retro + aim_dir) : retro;
                if (!burning && angle(body_x(x), dir) <= g.flip_tolerance_deg * kDeg) burning = true;
                const Command c{dir, burning ? b.entry_fraction : 0.0, kInf};
                const int ev = step(c, dir, hc);
                if (ev == 1) {
                    R.entry_status = "DEPLETED";
                    R.entry_propellant = m_start - x[13];
                    return fall("propellant ran out during the entry burn");
                }
                if (ev == 2) return finish(recovery::Outcome::GroundImpact, "reached the ground during the entry burn");
            }
        }
        R.entry_propellant = m_start - x[13];
        if (aim) R.entry_miss_end_m = predict(b, body, env, fr, t, x, 0.0, 0.0, glide.predictor_step_s).miss();
    }

    // 3-4. Glide with the predictor-corrector until the planned landing ignition.
    R.glide_start = t;
    double ad = 0.0;
    double ac = 0.0;
    double t_ig = kInf;
    if (plan) {   // S2-01: the glide flies unchanged to the plan's first time
        if (plan->t.front() < t - 1e-9) {
            throw std::invalid_argument("landing plan: its first time is before the glide starts");
        }
        t_ig = plan->t.front();
    }
    double next_update = t;
    R.alpha_cap_min_deg = glide.alpha_max_deg;
    std::string plan_why;
    for (int k = 0; k < 10000000; ++k) {
        if (t >= t_ig - 1e-9) break;
        if (t >= next_update - 1e-9) {
            next_update = t + glide.update_s;
            // Ignition from the approved planner (ballistic descent from this state).
            const auto pl = recovery::fly_return(b, site, tol, lim, g, po, t, y3(x), false, recovery::Phase::Descent);
            ++R.planner_calls;
            if (plan) {
                if (pl.landing_ignition > 0.0 && pl.landing_ignition < t_ig - 1e-9) {
                    throw std::invalid_argument("landing plan: the glide's own landing ignition comes before the plan's first time");
                }
            } else if (pl.landing_ignition > 0.0 && pl.landing_ignition <= t + glide.update_s) {
                t_ig = std::max(t, pl.landing_ignition);
            }
            if (pl.landing_ignition <= 0.0) plan_why = pl.reason;
            if (glide.enabled) {
                const MassProperties mp = mass_properties(b, body, x[13]);
                const Air A = air(env, pos(x));
                const double V = norm(detail::air_velocity(env, pos(x), vel(x), A.g));
                const double M = A.a > 0.0 ? V / A.a : 0.0;
                const double den = b.area() * body.cn_alpha.at(M) * (body.x_cp.at(M) - mp.x_cg);
                const double trim = den > 0.0 ? act.fin_area * act.fin_cn_delta * act.fin_limit_deg * kDeg * (act.fin_x - mp.x_cg) / den : kInf;
                const double cap = std::min(glide.alpha_max_deg * kDeg, glide.trim_fraction * trim);
                R.alpha_cap_min_deg = std::min(R.alpha_cap_min_deg, cap / kDeg);
                const double dp = glide.probe_deg * kDeg;
                const Prediction p0 = predict(b, body, env, fr, t, x, ad, ac, glide.predictor_step_s, glide.body_force_predictor ? &act : nullptr);
                const Prediction p1 = predict(b, body, env, fr, t, x, ad + dp, ac, glide.predictor_step_s, glide.body_force_predictor ? &act : nullptr);
                const Prediction p2 = predict(b, body, env, fr, t, x, ad, ac + dp, glide.predictor_step_s, glide.body_force_predictor ? &act : nullptr);
                if (p0.found && p1.found && p2.found) {
                    const double j11 = (p1.miss_e - p0.miss_e) / dp, j21 = (p1.miss_n - p0.miss_n) / dp;
                    const double j12 = (p2.miss_e - p0.miss_e) / dp, j22 = (p2.miss_n - p0.miss_n) / dp;
                    const double det = j11 * j22 - j12 * j21;
                    if (std::abs(det) > 1e-9) {
                        double nad = ad - (j22 * p0.miss_e - j12 * p0.miss_n) / det;
                        double nac = ac - (-j21 * p0.miss_e + j11 * p0.miss_n) / det;
                        const double mag = std::hypot(nad, nac);
                        if (mag > cap) {
                            nad *= cap / mag;
                            nac *= cap / mag;
                        }
                        ad = nad;
                        ac = nac;
                    }
                }
                R.max_alpha_cmd_deg = std::max(R.max_alpha_cmd_deg, std::hypot(ad, ac) / kDeg);
                if (glide.log) {
                    const Vec3 va_u = detail::air_velocity(env, pos(x), vel(x), A.g);
                    GuidedResult::GlideUpdate u;
                    u.t = t;
                    u.h = A.g.h;
                    u.v_air = V;
                    u.qbar = 0.5 * A.rho * V * V;
                    u.cap_deg = cap / kDeg;
                    u.alpha_flown_deg = angle(body_x(x), -1.0 * va_u) / kDeg;
                    u.ad_deg = ad / kDeg;
                    u.ac_deg = ac / kDeg;
                    u.miss_e = p0.miss_e;
                    u.miss_n = p0.miss_n;
                    const Prediction pn = predict(b, body, env, fr, t, x, ad, ac, glide.predictor_step_s, glide.body_force_predictor ? &act : nullptr);
                    u.miss_e_new = pn.miss_e;
                    u.miss_n_new = pn.miss_n;
                    R.glide_log.push_back(u);
                }
            }
        }
        const Air A = air(env, pos(x));
        const Vec3 va = detail::air_velocity(env, pos(x), vel(x), A.g);
        const double h = std::min(hc, std::max(t_ig - t, 1e-6));
        if (step(coast, glide_axis(va, pos(x), ad, ac), std::isfinite(t_ig) ? h : hc) == 2) {
            return finish(recovery::Outcome::GroundImpact,
                          "reached the ground before the landing ignition" + (plan_why.empty() ? std::string() : ": " + plan_why));
        }
    }
    R.landing_ignition = t;
    R.miss_at_ignition_m = predict(b, body, env, fr, t, x, 0.0, 0.0, glide.predictor_step_s).miss();

    // 5'. DC-3a stage 2: track the plan (S2-02) every control period, then the gate at the plan's last time.
    if (plan) {
        R.plan_used = true;
        R.plan_start_position_error = norm(plan->r.front() - pos(x));
        R.plan_start_velocity_error = norm(plan->v.front() - vel(x));
        Vec3 u = body_x(x);
        const double t_end = plan->t.back();
        while (t < t_end - 1e-9) {
            const double h = std::min(hc, t_end - t);
            const auto pc = track(*plan, t, t + 0.5 * h, pos(x), vel(x), gate_up(fr, t), u, b.turn_rate_deg * kDeg * h);
            R.plan_max_turn_cmd_deg_s = std::max(R.plan_max_turn_cmd_deg_s, angle(u, pc.u) / kDeg / h);
            u = pc.u;
            R.plan_max_position_error = std::max(R.plan_max_position_error, pc.position_error);
            R.plan_max_velocity_error = std::max(R.plan_max_velocity_error, pc.velocity_error);
            if (pc.cone_limited) R.plan_cone_limited_s += h;
            const int ev = step(Command{u, b.landing_fraction, pc.accel}, u, h);
            if (ev == 1) return fall("propellant ran out during the planned landing burn");
            if (ev == 2) return finish(recovery::Outcome::GroundImpact, "reached the ground before the plan's end");
        }
        R.gate = gate_checks(fr, tol, t, x);
        std::string failed;
        for (const auto& gc : R.gate) {
            if (!gc.pass) failed += (failed.empty() ? "" : ", ") + gc.name;
        }
        return finish(failed.empty() ? recovery::Outcome::GateReached : recovery::Outcome::GateMissed,
                      failed.empty() ? "" : "approach gate missed: " + failed);
    }

    // 5. Landing burn: P19-05 ZEM/ZEV to the approach gate on the 6-DoF state.
    const Air Aig = air(env, pos(x));
    const double f_full = b.mdot(b.landing_fraction) * recovery::kG0 * ascent::isp_at_pressure(b.isp_sl, b.isp_vac, Aig.p);
    const double g_loc = norm(detail::gravity_j2(pos(x)));
    const double a_plan = g.landing_plan_throttle * f_full / x[13] - g_loc;
    if (a_plan <= 0.0) return finish(recovery::Outcome::GateMissed, "landing thrust too low at the planning throttle");
    const double T0 = norm(recovery::ground_velocity_ecef(y3(x), t)) / a_plan;
    const double t_gate = t + T0;
    Vec3 u = body_x(x);
    Command cmd{u, b.landing_fraction, 0.0};
    double next_guid = t;
    const double om = earth::kRotationRate;
    while (t < t_gate - 1e-9) {
        if (t >= next_guid - 1e-9) {
            next_guid = t + g.dt;
            const double tgo = t_gate - t;
            const Vec3 r_ecef = recovery::eci_to_ecef(pos(x), t);
            const Vec3 d = r_ecef - fr.gate;
            const Vec3 w = recovery::ground_velocity_ecef(y3(x), t);
            const Vec3 p{dot(d, fr.te), dot(d, fr.tn), dot(d, fr.tu)};
            const Vec3 v{dot(w, fr.te), dot(w, fr.tn), dot(w, fr.tu)};
            const Vec3 om_v{0.0, 0.0, om};
            const Vec3 g_eff = detail::gravity_j2(r_ecef) - cross(om_v, cross(om_v, r_ecef));
            const Vec3 gt{dot(g_eff, fr.te), dot(g_eff, fr.tn), dot(g_eff, fr.tu)};
            Vec3 acmd{0.0, 0.0, 0.0};
            if (tgo > 1e-6) {
                const Vec3 zem = -1.0 * (p + v * tgo + gt * (0.5 * tgo * tgo));
                const Vec3 zev = -1.0 * (v + gt * tgo);
                acmd = zem * (6.0 / (tgo * tgo)) - zev * (2.0 / tgo);
            }
            if (norm(acmd) > 1e-9) {
                const Vec3 want_ecef = fr.te * acmd.x + fr.tn * acmd.y + fr.tu * acmd.z;
                u = turn(u, normalized(rot_z(want_ecef, om * t)), b.turn_rate_deg * kDeg * g.dt);
                cmd.accel = norm(acmd);
            } else {
                cmd.accel = 0.0;
            }
            cmd.u = u;
        }
        const double h = std::min(hc, t_gate - t);
        const int ev = step(cmd, u, h);
        if (ev == 1) return fall("propellant ran out during the landing burn");
        if (ev == 2) return finish(recovery::Outcome::GroundImpact, "reached the ground before the gate time");
    }
    {
        const Vec3 d = recovery::eci_to_ecef(pos(x), t) - fr.gate;
        const Vec3 w = recovery::ground_velocity_ecef(y3(x), t);
        const auto mk = [](const char* n, double value, double limit) {
            return recovery::GateCheck{n, value, limit, limit - std::abs(value), std::abs(value) <= limit};
        };
        R.gate = {mk("horizontal position error [m]", std::hypot(dot(d, fr.te), dot(d, fr.tn)), tol.horizontal_position),
                  mk("vertical position error [m]", dot(d, fr.tu), tol.vertical_position),
                  mk("horizontal speed [m/s]", std::hypot(dot(w, fr.te), dot(w, fr.tn)), tol.horizontal_speed),
                  mk("vertical speed [m/s]", dot(w, fr.tu), tol.vertical_speed)};
    }
    bool all = true;
    std::string failed;
    for (const auto& gc : R.gate) {
        if (!gc.pass) {
            all = false;
            failed += (failed.empty() ? "" : ", ") + gc.name;
        }
    }
    return finish(all ? recovery::Outcome::GateReached : recovery::Outcome::GateMissed, all ? "" : "approach gate missed: " + failed);
}

}  // namespace vtvl::orbit::recovery6
