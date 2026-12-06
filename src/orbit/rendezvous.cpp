// rendezvous.cpp - see rendezvous.hpp (DC-4b).
#include "orbit/rendezvous.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vtvl::orbit::rendezvous {

using core::Vec3;

namespace {

constexpr double kG0 = 9.80665;
constexpr double kPi = std::numbers::pi;

struct Frame {
    Vec3 r, s, h;      // radial, along-track, normal
    Vec3 omega;        // the frame's angular velocity
};

// The LVLH frame and its exact angular velocity: the in-plane rate |h| / r^2 about h, and, under an acceleration out of
// the orbit plane (J2), the plane's rotation r (a . h_hat) / |h| about the radial axis.
Frame lvlh(const State& t, const GravityModel* g = nullptr, double time = 0.0) {
    const Vec3 hv = cross(t.r, t.v);
    Frame f;
    f.r = normalized(t.r);
    f.h = normalized(hv);
    f.s = cross(f.h, f.r);
    f.omega = f.h * (norm(hv) / dot(t.r, t.r));
    if (g != nullptr) f.omega = f.omega + f.r * (norm(t.r) * dot(gravity_acceleration(*g, t.r, time), f.h) / norm(hv));
    return f;
}

Vec3 to_lvlh(const Frame& f, const Vec3& a) { return {dot(a, f.r), dot(a, f.s), dot(a, f.h)}; }

void rel(const State& target, const State& chaser, Vec3& pos, Vec3& vel, const GravityModel* g, double time = 0.0) {
    const Frame f = lvlh(target, g, time);
    const Vec3 dr = chaser.r - target.r;
    pos = to_lvlh(f, dr);
    vel = to_lvlh(f, chaser.v - target.v - cross(f.omega, dr));
}

Vec3 from_lvlh(const Frame& f, const Vec3& a) { return f.r * a.x + f.s * a.y + f.h * a.z; }

struct Craft {
    State s;
    double m{0.0};
};

// DRAG-04: the target (the spacecraft) coasts with its own ballistic coefficient when the plan gives one (> 0); the
// tanker keeps g's. Without drag, or with no target value, the target's model is g itself.
GravityModel for_target(const GravityModel& g, const Plan& p) {
    GravityModel t = g;
    if (g.drag_bc > 0.0 && p.target_drag_bc > 0.0) t.drag_bc = p.target_drag_bc;
    return t;
}

State coast(const State& s, double t0, double t1, const GravityModel& g, const IntegrationOptions& o) {
    if (t1 <= t0) return s;
    const auto r = propagate(s, t0, t1, g, o);
    if (!r.ok) throw std::runtime_error("rendezvous: propagation failed (" + r.error + ")");
    return r.state;
}

void burn(Craft& c, std::vector<Burn>& out, const std::string& name, double t, const Vec3& dv, double isp) {
    Burn b{name, t, dv, c.m, 0.0};
    c.s.v = c.s.v + dv;
    c.m *= std::exp(-norm(dv) / (kG0 * isp));
    b.mass_after = c.m;
    out.push_back(b);
}

// The local circular velocity in the current orbit plane: horizontal, with v^2 / r equal to the local radial gravity
// (J2 included), so the orbit starts without radial acceleration mismatch.
Vec3 circular_velocity(const State& s, const GravityModel& g, double time) {
    const Vec3 hn = normalized(cross(s.r, s.v));
    const double gr = -dot(gravity_acceleration(g, s.r, time), normalized(s.r));
    return normalized(cross(hn, s.r)) * std::sqrt(gr * norm(s.r));
}

// The signed angle from the target to the chaser in the target's orbit plane (positive ahead), radians.
double phase_angle(const State& target, const State& chaser) {
    const Frame f = lvlh(target);
    const Vec3 c = to_lvlh(f, chaser.r);
    return std::atan2(c.y, c.x);
}

struct Raised {
    Craft tanker;
    State target;
    double t{0.0};
    std::vector<Burn> burns;
};

// From the end of the lowering at t_low, wait `w`, then the Hohmann raise to the target's radius.
Raised raise_after(const Craft& tk0, const State& tg0, double t_low, double w, const Plan& p, const GravityModel& g,
                   const IntegrationOptions& o) {
    Raised R;
    R.tanker = tk0;
    R.tanker.s = coast(tk0.s, t_low, t_low + w, g, o);
    R.target = coast(tg0, t_low, t_low + w, for_target(g, p), o);
    double t = t_low + w;
    const double r1 = norm(R.tanker.s.r);
    const double r2 = norm(R.target.r);
    const double at = 0.5 * (r1 + r2);
    const double v1 = std::sqrt(g.mu * (2.0 / r1 - 1.0 / at));
    burn(R.tanker, R.burns, "raise 1", t, normalized(R.tanker.s.v) * (v1 - norm(R.tanker.s.v)), p.isp);
    const double th = kPi * std::sqrt(at * at * at / g.mu);
    R.tanker.s = coast(R.tanker.s, t, t + th, g, o);
    R.target = coast(R.target, t, t + th, for_target(g, p), o);
    t += th;
    burn(R.tanker, R.burns, "raise 2", t, circular_velocity(R.tanker.s, g, t) - R.tanker.s.v, p.isp);
    R.t = t;
    return R;
}

// An HCW two-impulse leg from t0 to t0 + T to the LVLH point p1, corrected by Newton on the propagated relative
// position (in-plane always; the cross-track component too unless the leg is a half orbit, where it cannot be
// controlled: z(T) = -z0 whatever the impulse). The second impulse stops the relative motion.
void hcw_leg(Craft& tk, State& tg, double& t, double T, double orbits, const Vec3& p1, const Plan& p, const GravityModel& g,
             const IntegrationOptions& o, const std::string& name, std::vector<Burn>& burns, long& iters, Vec3& miss,
             double& arrival_speed) {
    Vec3 p0, v0;
    rel(tg, tk.s, p0, v0, &g, t);
    const double n = norm(lvlh(tg).omega);
    Vec3 dvl = hcw_first_impulse(p0, v0, p1, n, T);
    const bool z_free = std::abs(std::sin(2.0 * kPi * orbits)) < 1e-3;   // a half (or whole) orbit: cross-track uncontrollable
    if (z_free) dvl.z = -v0.z;                              // stop the cross-track drift instead
    const State tg1 = coast(tg, t, t + T, for_target(g, p), o);
    const auto arrive = [&](const Vec3& d) {
        State s = tk.s;
        s.v = s.v + from_lvlh(lvlh(tg), d);
        const State s1 = coast(s, t, t + T, g, o);
        Vec3 q, w;
        rel(tg1, s1, q, w, &g, t + T);
        return q;
    };
    Vec3 e = arrive(dvl) - p1;
    for (int it = 0; it < p.max_newton; ++it) {
        const double err = z_free ? std::hypot(e.x, e.y) : norm(e);
        if (err < p.tol_position) break;
        ++iters;
        // finite-difference Jacobian of the arrival position on the impulse (LVLH)
        double J[3][3];
        const double h = 1e-4;
        for (int j = 0; j < 3; ++j) {
            Vec3 d = dvl;
            (j == 0 ? d.x : j == 1 ? d.y : d.z) += h;
            const Vec3 ej = arrive(d) - p1;
            J[0][j] = (ej.x - e.x) / h;
            J[1][j] = (ej.y - e.y) / h;
            J[2][j] = (ej.z - e.z) / h;
        }
        Vec3 step;
        if (z_free) {   // in-plane 2x2
            const double det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
            step.x = (J[1][1] * e.x - J[0][1] * e.y) / det;
            step.y = (-J[1][0] * e.x + J[0][0] * e.y) / det;
        } else {        // 3x3 by Cramer
            const auto det3 = [](double a[3][3]) {
                return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                       a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
            };
            const double D = det3(J);
            const double rhs[3] = {e.x, e.y, e.z};
            double xs[3];
            for (int c = 0; c < 3; ++c) {
                double M[3][3];
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j) M[i][j] = j == c ? rhs[i] : J[i][j];
                xs[c] = det3(M) / D;
            }
            step = {xs[0], xs[1], xs[2]};
        }
        dvl = dvl - step;
        e = arrive(dvl) - p1;
    }
    burn(tk, burns, name + " 1", t, from_lvlh(lvlh(tg), dvl), p.isp);
    tk.s = coast(tk.s, t, t + T, g, o);
    tg = tg1;
    t += T;
    Vec3 q, w;
    rel(tg, tk.s, q, w, &g, t);
    miss = q - p1;
    arrival_speed = norm(w);
    // stop: the chaser's velocity becomes the target's plus the frame's rotation at the relative position
    const Frame f = lvlh(tg, &g, t);
    const Vec3 want = tg.v + cross(f.omega, tk.s.r - tg.r);
    burn(tk, burns, name + " 2", t, want - tk.s.v, p.isp);
}

// FA-02: the first impulse (LVLH) that takes the chaser to p1 in time T, with no stop: HCW, then Newton on the
// propagated relative position (3x3, T is short), to p.tol_position.
Vec3 aim_impulse(const Craft& tk, const State& tg, double t, double T, const Vec3& p1, const Plan& p, const GravityModel& g,
                 const IntegrationOptions& o, long& iters) {
    Vec3 p0, v0;
    rel(tg, tk.s, p0, v0, &g, t);
    const double n = norm(lvlh(tg).omega);
    Vec3 dvl = hcw_first_impulse(p0, v0, p1, n, T);
    const State tg1 = coast(tg, t, t + T, for_target(g, p), o);
    const auto arrive = [&](const Vec3& d) {
        State s = tk.s;
        s.v = s.v + from_lvlh(lvlh(tg), d);
        const State s1 = coast(s, t, t + T, g, o);
        Vec3 q, w;
        rel(tg1, s1, q, w, &g, t + T);
        return q;
    };
    Vec3 e = arrive(dvl) - p1;
    for (int it = 0; it < p.max_newton && norm(e) >= p.tol_position; ++it) {
        ++iters;
        double J[3][3];
        const double h = 1e-5;
        for (int j = 0; j < 3; ++j) {
            Vec3 d = dvl;
            (j == 0 ? d.x : j == 1 ? d.y : d.z) += h;
            const Vec3 ej = arrive(d) - p1;
            J[0][j] = (ej.x - e.x) / h;
            J[1][j] = (ej.y - e.y) / h;
            J[2][j] = (ej.z - e.z) / h;
        }
        const auto det3 = [](double a[3][3]) {
            return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                   a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
        };
        const double D = det3(J);
        const double rhs[3] = {e.x, e.y, e.z};
        double xs[3];
        for (int c = 0; c < 3; ++c) {
            double M[3][3];
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) M[i][j] = j == c ? rhs[i] : J[i][j];
            xs[c] = det3(M) / D;
        }
        dvl = dvl - Vec3{xs[0], xs[1], xs[2]};
        e = arrive(dvl) - p1;
    }
    return dvl;
}

}  // namespace

void Plan::validate() const {
    if (!(phasing_altitude > 0.0 && hold_distance > 0.0 && transfer_orbits > 0.0 && hold_orbits >= 0.0 && closing_orbits > 0.0 &&
          isp > 0.0 && max_wait_days > 0.0 && min_wait_s >= 0.0 && tol_position > 0.0 && max_newton > 0)) {
        throw std::invalid_argument("rendezvous: invalid plan");
    }
    if (!(target_drag_bc >= 0.0)) throw std::invalid_argument("rendezvous: invalid target ballistic coefficient");
    if (!(standoff >= 0.0) || (standoff > 0.0 && !(approach_speed > 0.0 && pulse_s > 0.0 && standoff < hold_distance))) {
        throw std::invalid_argument("rendezvous: invalid final approach (standoff >= 0 and below the hold distance; speed, pulse > 0)");
    }
}

void relative_lvlh(const State& target, const State& chaser, Vec3& pos, Vec3& vel) { rel(target, chaser, pos, vel, nullptr); }

Vec3 hcw_first_impulse(const Vec3& p0, const Vec3& v0, const Vec3& p1, double n, double T) {
    const double c = std::cos(n * T), s = std::sin(n * T), nt = n * T;
    // Phi_rr p0
    const Vec3 rr{(4.0 - 3.0 * c) * p0.x, 6.0 * (s - nt) * p0.x + p0.y, c * p0.z};
    const Vec3 d = p1 - rr;
    // Phi_rv (in-plane 2x2, and z)
    const double a11 = s / n, a12 = 2.0 * (1.0 - c) / n, a21 = -2.0 * (1.0 - c) / n, a22 = (4.0 * s - 3.0 * nt) / n;
    const double det = a11 * a22 - a12 * a21;
    Vec3 vneed{(a22 * d.x - a12 * d.y) / det, (-a21 * d.x + a11 * d.y) / det, 0.0};
    vneed.z = std::abs(s) > 1e-12 ? d.z * n / s : v0.z;
    return vneed - v0;
}

Result fly(const State& target0, const State& tanker0, double tanker_mass, const Plan& p, const Docking& dock, const GravityModel& g,
           const IntegrationOptions& o) {
    p.validate();
    if (!(tanker_mass > 0.0)) throw std::invalid_argument("rendezvous: invalid tanker mass");
    if (p.standoff > 0.0 && !(p.approach_speed <= dock.max_speed)) {
        throw std::invalid_argument("rendezvous: the approach speed is above the docking criterion");
    }
    Result R;
    Craft tk{tanker0, tanker_mass};
    State tg = target0;
    double t = 0.0;
    // 1. lower
    const double r_phase = earth::kRadius + p.phasing_altitude;
    {
        const double r1 = norm(tk.s.r);
        if (!(r_phase < r1)) throw std::invalid_argument("rendezvous: the phasing orbit is not below the tanker");
        const double at = 0.5 * (r1 + r_phase);
        const double v1 = std::sqrt(g.mu * (2.0 / r1 - 1.0 / at));
        burn(tk, R.burns, "lower 1", t, normalized(tk.s.v) * (v1 - norm(tk.s.v)), p.isp);
        const double th = kPi * std::sqrt(at * at * at / g.mu);
        tk.s = coast(tk.s, t, t + th, g, o);
        tg = coast(tg, t, t + th, for_target(g, p), o);
        t += th;
        burn(tk, R.burns, "lower 2", t, circular_velocity(tk.s, g, t) - tk.s.v, p.isp);

    }
    // 2-3. phase and raise: the wait w at which the arrival lies hold_distance behind
    const double r_t = norm(tg.r);
    const double want = -p.hold_distance / r_t;
    const auto f = [&](double w) {
        const Raised x = raise_after(tk, tg, t, w, p, g, o);
        return std::remainder(phase_angle(x.target, x.tanker.s) - want, 2.0 * kPi);
    };
    // The drift rate, measured over one day of phasing (the J2 field makes the Kepler estimate inexact).
    const double e0 = f(0.0);
    const double rate = std::remainder(f(86400.0) - e0, 2.0 * kPi) / 86400.0;
    if (!(rate > 0.0)) throw std::runtime_error("rendezvous: the tanker does not gain on the target in the phasing orbit");
    double gain = std::fmod(-e0, 2.0 * kPi);
    if (gain < 0.0) gain += 2.0 * kPi;
    // Newton with the mean drift rate as the derivative (the wrapped error is smooth near its root; a secant across
    // the wrap would jump), then a secant once close.
    double ww = gain / rate;
    while (ww < p.min_wait_s) ww += 2.0 * kPi / rate;
    if (ww > p.max_wait_days * 86400.0) throw std::runtime_error("rendezvous: the phasing wait exceeds max_wait_days");
    double fw = f(ww);
    double w_prev = ww, f_prev = fw;
    for (int it = 0; it < 60 && std::abs(fw) > 1e-13; ++it) {
        double wn;
        if (it > 0 && std::abs(fw - f_prev) > 1e-15 && std::abs(fw) < 1e-3) {
            wn = ww - fw * (ww - w_prev) / (fw - f_prev);
        } else {
            wn = ww - fw / rate;
        }
        while (wn < p.min_wait_s) wn += 2.0 * kPi / rate;
        w_prev = ww;
        f_prev = fw;
        ww = wn;
        fw = f(ww);
        if (std::abs(ww - w_prev) < 1e-7) break;
    }
    if (!(std::abs(fw) < 1e-9)) throw std::runtime_error("rendezvous: the phasing wait did not converge");
    const double wb = ww;
    R.wait_s = wb;
    if (p.targeted_raise) {   // TR-A1: the wait and the raise-1 magnitude solved together (Newton on the propagated
                              // states) so that the tanker's apsis after the raise is on the hold point (radial 0, along
                              // -hold_distance); raise 2 the local circular speed; the transfer to the hold point cleans up
        R.targeted_raise = true;
        const auto apsis = [&](const Craft& c0, const State& t0s, double tb, double dv1, Craft& c1, State& t1s, double& ta) {
            Craft c = c0;
            c.s.v = c.s.v + normalized(c.s.v) * dv1;
            const double r1 = norm(c.s.r), r2 = norm(t0s.r);
            const double at = 0.5 * (r1 + r2);
            const double th = kPi * std::sqrt(at * at * at / g.mu);
            double lo = 0.7 * th, hi = 1.3 * th;
            const auto rv = [&](double dt) { const State e = coast(c.s, tb, tb + dt, g, o); return dot(e.r, e.v); };
            double flo = rv(lo);
            for (int k = 0; k < 60 && hi - lo > 1e-4; ++k) {
                const double m = 0.5 * (lo + hi);
                const double fm = rv(m);
                if ((fm > 0.0) == (flo > 0.0)) { lo = m; flo = fm; } else { hi = m; }
            }
            ta = 0.5 * (lo + hi);
            c1 = c;
            c1.s = coast(c.s, tb, tb + ta, g, o);
            t1s = coast(t0s, tb, tb + ta, for_target(g, p), o);
        };
        const auto F = [&](double w, double dv1, Vec3& q) {
            Craft c0 = tk;
            c0.s = coast(tk.s, t, t + w, g, o);
            const State t0s = coast(tg, t, t + w, for_target(g, p), o);
            Craft c1;
            State t1s;
            double ta = 0.0;
            apsis(c0, t0s, t + w, dv1, c1, t1s, ta);
            Vec3 w2;
            rel(t1s, c1.s, q, w2, &g, t + w + ta);
            q = q - Vec3{0.0, -p.hold_distance, 0.0};
        };
        double w = wb;
        double dv1;
        {
            const State s0 = coast(tk.s, t, t + w, g, o);
            const State t0s = coast(tg, t, t + w, for_target(g, p), o);
            const double r1 = norm(s0.r), r2 = norm(t0s.r), at = 0.5 * (r1 + r2);
            dv1 = std::sqrt(g.mu * (2.0 / r1 - 1.0 / at)) - norm(s0.v);
        }
        Vec3 q;
        F(w, dv1, q);
        int it = 0;
        for (; it < p.max_newton && std::hypot(q.x, q.y) > 1.0; ++it) {
            Vec3 qa, qb;
            F(w + 1.0, dv1, qa);
            F(w, dv1 + 1e-3, qb);
            const double j11 = qa.x - q.x, j12 = (qb.x - q.x) / 1e-3, j21 = qa.y - q.y, j22 = (qb.y - q.y) / 1e-3;
            const double det = j11 * j22 - j12 * j21;
            w -= (j22 * q.x - j12 * q.y) / det;
            dv1 -= (-j21 * q.x + j11 * q.y) / det;
            F(w, dv1, q);
        }
        R.raise_iterations = it;
        if (!(std::hypot(q.x, q.y) <= 1.0)) throw std::runtime_error("rendezvous: the targeted raise did not converge");
        {
            const State s0 = coast(tk.s, t, t + wb, g, o);
            const State t0s = coast(tg, t, t + wb, for_target(g, p), o);
            const double r1 = norm(s0.r), r2 = norm(t0s.r), at = 0.5 * (r1 + r2);
            R.raise_correction = std::abs(dv1 - (std::sqrt(g.mu * (2.0 / r1 - 1.0 / at)) - norm(s0.v)));
        }
        R.raise_wait_change_s = w - wb;
        R.wait_s = w;
        tk.s = coast(tk.s, t, t + w, g, o);
        tg = coast(tg, t, t + w, for_target(g, p), o);
        t += w;
        burn(tk, R.burns, "raise 1", t, normalized(tk.s.v) * dv1, p.isp);
        Craft c1;
        State t1s;
        double ta = 0.0;
        apsis(tk, tg, t, 0.0, c1, t1s, ta);
        tk = c1;
        tg = t1s;
        t += ta;
        burn(tk, R.burns, "raise 2", t, circular_velocity(tk.s, g, t) - tk.s.v, p.isp);
    } else {
        Raised x = raise_after(tk, tg, t, wb, p, g, o);
        tk = x.tanker;
        tg = x.target;
        t = x.t;
        R.burns.insert(R.burns.end(), x.burns.begin(), x.burns.end());
    }
    Vec3 q, w;
    rel(tg, tk.s, q, w, &g, t);
    R.arrival_lvlh = q;
    {
        const auto node_inc = [](const State& s, double& node, double& inc) {
            const Vec3 h = cross(s.r, s.v);
            node = std::atan2(h.x, -h.y);
            inc = std::acos(std::clamp(h.z / norm(h), -1.0, 1.0));
        };
        double n1, i1, n2, i2;
        node_inc(tk.s, n1, i1);
        node_inc(tg, n2, i2);
        R.arrival_node_difference_deg = std::remainder(n1 - n2, 2.0 * kPi) * 180.0 / kPi;
        R.arrival_inclination_difference_deg = (i1 - i2) * 180.0 / kPi;
    }
    // 4. to the hold point
    const double period = 2.0 * kPi / norm(lvlh(tg).omega);
    {   // with the targeted raise, the leg cleans up what is left
        Vec3 miss;
        double sp = 0.0;
        hcw_leg(tk, tg, t, p.transfer_orbits * period, p.transfer_orbits, {0.0, -p.hold_distance, 0.0}, p, g, o, "to hold", R.burns,
                R.newton_iterations, R.hold_error_lvlh, sp);
    }
    R.t_hold = t;
    // 5. hold, with the cross-track correction: the half-orbit legs cannot move the cross-track position, so the
    // relative orbit-plane offset left by the phasing (the two altitudes regress at different J2 rates) is removed at
    // the relative node (the first crossing of z = 0 in the hold) by an out-of-plane impulse that cancels the z rate
    // (in the LVLH frame with its exact rotation, J2 included).
    // 6. The closing starts where the residual cross-track offset crosses zero, at or after the end of the hold
    // (within half an orbit), and its first impulse stops the z rate there.
    const double th = p.hold_orbits * period;
    const double t_end_hold = t + th;
    const auto zt = [&](const Craft& a, const State& b, double t0, double dt) {
        const State sa = coast(a.s, t0, t0 + dt, g, o);
        const State sb = coast(b, t0, t0 + dt, for_target(g, p), o);
        Vec3 qz, wz;
        rel(sb, sa, qz, wz, &g, t0 + dt);
        return qz.z;
    };
    // the first zero of z after t0 within `span` (bisection to 1 us); -1 if none
    const auto node_after = [&](const Craft& a, const State& b, double t0, double span) {
        const double z0 = zt(a, b, t0, 0.0);
        if (std::abs(z0) <= 1e-12) return 0.0;
        double lo = 0.0, hi = -1.0;
        for (double dt = period / 64.0; dt <= span + 1e-9; dt += period / 64.0) {
            if (zt(a, b, t0, dt) * z0 <= 0.0) {
                hi = dt;
                break;
            }
            lo = dt;
        }
        if (hi < 0.0) return -1.0;
        for (int it = 0; it < 60 && hi - lo > 1e-6; ++it) {
            const double m = 0.5 * (lo + hi);
            (zt(a, b, t0, m) * z0 > 0.0 ? lo : hi) = m;
        }
        return hi;
    };
    struct Finish {
        Craft tk;
        State tg;
        double t{0.0}, t_close{0.0}, approach{0.0};
        std::vector<Burn> burns;
        long iters{0};
    };
    // from (tk0, tg0, t0): the plane impulse dvz (if plane), the hold, the node, the closing
    const auto finish = [&](const Craft& tk0, const State& tg0, double t0, bool plane, double dvz) {
        Finish F{tk0, tg0, t0, 0.0, 0.0, {}, 0};
        if (plane) burn(F.tk, F.burns, "plane", F.t, lvlh(F.tg).h * dvz, p.isp);
        F.tk.s = coast(F.tk.s, F.t, t_end_hold, g, o);
        F.tg = coast(F.tg, F.t, t_end_hold, for_target(g, p), o);
        F.t = t_end_hold;
        const double dn = node_after(F.tk, F.tg, F.t, 0.5 * period);
        if (dn > 0.0) {
            F.tk.s = coast(F.tk.s, F.t, F.t + dn, g, o);
            F.tg = coast(F.tg, F.t, F.t + dn, for_target(g, p), o);
            F.t += dn;
        }
        F.t_close = F.t;
        Vec3 m;
        hcw_leg(F.tk, F.tg, F.t, p.closing_orbits * period, p.closing_orbits, {0.0, -p.standoff, 0.0}, p, g, o, "close", F.burns, F.iters,
                m, F.approach);
        return F;
    };
    Finish F;
    {
        Vec3 q0, w0;
        rel(tg, tk.s, q0, w0, &g, t);
        const double dn = std::abs(q0.z) > p.tol_position ? node_after(tk, tg, t, std::min(th, 0.75 * period)) : -1.0;
        if (dn > 0.0) {
            Craft tkn = tk;
            tkn.s = coast(tk.s, t, t + dn, g, o);
            const State tgn = coast(tg, t, t + dn, for_target(g, p), o);
            const double tn = t + dn;
            Vec3 qn, wn;
            rel(tgn, tkn.s, qn, wn, &g, tn);
            F = finish(tkn, tgn, tn, true, -wn.z);
        } else {
            if (std::abs(q0.z) > p.tol_position) R.reason = "no relative node in the hold: the cross-track offset is left";
            F = finish(tk, tg, t, false, 0.0);
        }
    }
    R.burns.insert(R.burns.end(), F.burns.begin(), F.burns.end());
    R.newton_iterations += F.iters;
    R.hold_s = F.t_close - R.t_hold;
    R.approach_speed = F.approach;
    tk = F.tk;
    tg = F.tg;
    t = F.t;
    if (p.standoff > 0.0) {   // FA-02: the pulsed straight-line approach from the standoff, contact at speed
        R.final_approach = true;
        const double t_start = t;
        double y = -p.standoff;
        const auto lateral = [&](const Craft& a, const State& b, double tt) {
            Vec3 ql, wl;
            rel(b, a.s, ql, wl, &g, tt);
            return std::hypot(ql.x, ql.z);
        };
        while (y < -1e-9) {
            const double step = std::min(p.pulse_s, -y / p.approach_speed);
            const double y1 = step < p.pulse_s ? 0.0 : y + p.approach_speed * p.pulse_s;
            const Vec3 dvl = aim_impulse(tk, tg, t, step, {0.0, y1, 0.0}, p, g, o, R.newton_iterations);
            const Vec3 dv = from_lvlh(lvlh(tg), dvl);
            burn(tk, R.burns, "approach " + std::to_string(R.approach_pulses + 1), t, dv, p.isp);
            R.approach_dv += norm(dv);
            ++R.approach_pulses;
            // the midpoint and the end of the segment, for the lateral offset along the line
            Craft mid = tk;
            mid.s = coast(tk.s, t, t + 0.5 * step, g, o);
            R.approach_max_lateral = std::max(R.approach_max_lateral, lateral(mid, coast(tg, t, t + 0.5 * step, for_target(g, p), o), t + 0.5 * step));
            tk.s = coast(tk.s, t, t + step, g, o);
            tg = coast(tg, t, t + step, for_target(g, p), o);
            t += step;
            R.approach_max_lateral = std::max(R.approach_max_lateral, lateral(tk, tg, t));
            y = y1;
            if (R.approach_pulses > 100000) throw std::runtime_error("rendezvous: the final approach does not end");
        }
        R.approach_s = t - t_start;
    }
    R.t_contact = t;
    rel(tg, tk.s, R.contact_position_lvlh, R.contact_velocity_lvlh, &g, t);
    R.contact_speed = norm(R.contact_velocity_lvlh);
    if (R.final_approach) R.approach_speed = R.contact_speed;   // not braked: the speed at contact is the approach's
    // lateral: the relative position across the approach direction (the closing came along the track): radial and normal
    R.lateral_offset = std::hypot(R.contact_position_lvlh.x, R.contact_position_lvlh.z);
    R.docking_ok = R.contact_speed <= dock.max_speed && R.lateral_offset <= dock.max_lateral &&
                   R.misalignment_deg <= dock.max_misalignment_deg;
    for (const auto& b : R.burns) R.dv_total += norm(b.dv);
    R.mass_end = tk.m;
    R.propellant = tanker_mass - tk.m;
    R.tanker_end = tk.s;
    R.target_end = tg;
    R.ok = true;
    if (!R.docking_ok) R.reason += (R.reason.empty() ? "" : "; ") + std::string("docking criteria not met");
    return R;
}

}  // namespace vtvl::orbit::rendezvous
