// ascent.cpp - see ascent.hpp (Phase 18, revised 18b).
#include "orbit/ascent.hpp"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include "orbit/dop853.hpp"
#include "orbit/frames.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::orbit::ascent {

using core::Vec3;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kUssaR0 = 6356766.0;  // USSA-1976 geopotential reference radius [m]

Vec3 pos(const Y& y) { return {y[0], y[1], y[2]}; }
Vec3 vel(const Y& y) { return {y[3], y[4], y[5]}; }

Vec3 rot_z(const Vec3& a, double theta) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    return {c * a.x - s * a.y, s * a.x + c * a.y, a.z};
}

Vec3 air_velocity(const Y& y) {
    const Vec3 r = pos(y);
    const Vec3 w{0.0, 0.0, earth::kRotationRate};
    return vel(y) - cross(w, r);
}

// J2 gravity, written out (the same model as propagator.hpp G1).
Vec3 gravity(const Vec3& r) {
    const double rr = norm(r);
    const double c = 1.5 * earth::kJ2 * (earth::kRadius / rr) * (earth::kRadius / rr);
    const double s = 5.0 * (r.z / rr) * (r.z / rr);
    const double f = -earth::kMu / (rr * rr * rr);
    return {f * r.x * (1.0 + c * (1.0 - s)), f * r.y * (1.0 + c * (1.0 - s)), f * r.z * (1.0 + c * (3.0 - s))};
}

struct Pad {
    Vec3 r;
    Vec3 up;     // geodetic vertical (ECEF = ECI at t = 0)
    Vec3 east;
    Vec3 north;
};

Pad make_pad(const Mission& m) {
    const double lat = m.latitude_deg * kDeg;
    Pad p;
    p.r = geodetic_to_ecef({lat, 0.0, 0.0});
    p.up = {std::cos(lat), 0.0, std::sin(lat)};
    p.east = {0.0, 1.0, 0.0};
    p.north = cross(p.up, p.east);
    return p;
}

// What the engines are doing in a phase.
struct Thrusting {
    const StageSpec* stage{nullptr};
    double mdot_max{0.0};                                   // 0: coasting
    std::function<Vec3(double, const Y&, const Vec3&)> u;   // (t, y, v_rel) -> unit thrust direction
};

struct Eval {
    Y dy{};
    Sample s;
};

Eval evaluate(double t, const Y& y, const Vehicle& v, const Thrusting& th, Phase phase) {
    const Vec3 r = pos(y);
    const Vec3 vv = vel(y);
    const double m = y[6];
    const double z = ecef_to_geodetic(r).h;  // altitude does not depend on the rotation about z
    const auto atm = world::ussa1976_state(z, kUssaR0);
    const Vec3 v_rel = air_velocity(y);
    const double vr = norm(v_rel);

    double f = 0.0;
    double thr = 0.0;
    double isp = 0.0;
    Vec3 u{0.0, 0.0, 0.0};
    if (th.mdot_max > 0.0) {
        isp = isp_at_pressure(th.stage->isp_sl, th.stage->isp_vac, atm.pressure_pa);
        const double f_full = th.mdot_max * kG0 * isp;
        // The throttle that holds the acceleration limit, within the engine's range (P18-04).
        thr = std::clamp(v.max_accel_g * kG0 * m / f_full, v.throttle_min, v.throttle_max);
        f = thr * f_full;
        u = th.u(t, y, v_rel);
    }
    const double mach = atm.speed_of_sound_m_s > 0.0 ? vr / atm.speed_of_sound_m_s : 0.0;
    Vec3 a_drag{0.0, 0.0, 0.0};
    if (atm.density_kg_m3 > 0.0) {
        a_drag = v_rel * (-0.5 * atm.density_kg_m3 * vr * v.cd(mach) * v.area() / m);
    }
    const Vec3 g = gravity(r);
    const double a_t = f / m;
    const Vec3 acc = g + u * a_t + a_drag;
    const Vec3 vh = normalized(vv);

    Eval e;
    e.dy = {vv.x, vv.y, vv.z, acc.x, acc.y, acc.z, -thr * th.mdot_max, a_t, -dot(g, vh), -dot(a_drag, vh),
            a_t * (1.0 - dot(u, vh))};
    const double rn = norm(r);
    e.s = Sample{t, phase, z, norm(vv), vr, std::asin(std::clamp(dot(r, vv) / (rn * norm(vv)), -1.0, 1.0)) / kDeg,
                 m, thr, f, a_t / kG0, 0.5 * atm.density_kg_m3 * vr * vr, mach, isp};
    return e;
}

IntegrationResult<11> step(const Vehicle& v, const Thrusting& th, Phase phase, double t0, const Y& y0, double t1,
                           const Options& opt) {
    IntegrationOptions io;
    io.rtol = opt.rtol;
    io.atol = opt.atol;
    io.max_steps = 200'000;  // per interval: a stiff, runaway trajectory fails instead of crawling
    return integrate_dop853<11>([&](double t, const Y& y) { return evaluate(t, y, v, th, phase).dy; }, t0, y0, t1, io);
}

struct Recorder {
    Flight& f;
    bool keep;
    void add(const Sample& s) {
        if (s.dynamic_pressure > f.max_q) {
            f.max_q = s.dynamic_pressure;
            f.max_q_time = s.t;
            f.max_q_mach = s.mach;
        }
        f.max_accel_g = std::max(f.max_accel_g, s.accel_g);
        if (s.thrust > 0.0) f.min_throttle = std::min(f.min_throttle, s.throttle);
        if (keep) f.log.push_back(s);
    }
};

// Fly a phase until event(t, y) falls through zero (located to 1e-10 s by the Illinois method),
// or until t_end if there is no event. Returns false (with f.error set) on failure.
void refine_max_q(const Vehicle& v, const Thrusting& th, Phase phase, const std::vector<std::pair<double, Y>>& pts,
                  const Options& opt, Recorder& rec);

bool run_phase_inner(const Vehicle& v, const Thrusting& th, Phase phase, double& t, Y& y, const Options& opt,
                     const std::function<double(double, const Y&)>& event, double t_end, Recorder& rec,
                     std::vector<std::pair<double, Y>>& pts);

bool run_phase(const Vehicle& v, const Thrusting& th, Phase phase, double& t, Y& y, const Options& opt,
               const std::function<double(double, const Y&)>& event, double t_end, Recorder& rec) {
    std::vector<std::pair<double, Y>> pts;
    const bool ok = run_phase_inner(v, th, phase, t, y, opt, event, t_end, rec, pts);
    if (ok) refine_max_q(v, th, phase, pts, opt, rec);
    return ok;
}

// The sampled peak of q in this phase, if interior, is refined by golden-section search on
// [t_(k-1), t_(k+1)] (re-integrating from the stored state at t_(k-1)) to 1e-6 s.
void refine_max_q(const Vehicle& v, const Thrusting& th, Phase phase, const std::vector<std::pair<double, Y>>& pts,
                  const Options& opt, Recorder& rec) {
    if (pts.size() < 3) return;
    std::size_t k = 0;
    double best = -1.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const double q = evaluate(pts[i].first, pts[i].second, v, th, phase).s.dynamic_pressure;
        if (q > best) {
            best = q;
            k = i;
        }
    }
    if (k == 0 || k + 1 == pts.size() || best <= 0.0) return;
    const double t0 = pts[k - 1].first;
    const Y& y0 = pts[k - 1].second;
    const auto q_at = [&](double tt) {
        const auto r = step(v, th, phase, t0, y0, tt, opt);
        return evaluate(tt, r.y, v, th, phase).s;
    };
    const double gr = (std::sqrt(5.0) - 1.0) / 2.0;
    double lo = t0;
    double hi = pts[k + 1].first;
    double c = hi - gr * (hi - lo);
    double d = lo + gr * (hi - lo);
    Sample sc = q_at(c);
    Sample sd = q_at(d);
    while (hi - lo > 1e-6) {
        if (sc.dynamic_pressure > sd.dynamic_pressure) {
            hi = d;
            d = c;
            sd = sc;
            c = hi - gr * (hi - lo);
            sc = q_at(c);
        } else {
            lo = c;
            c = d;
            sc = sd;
            d = lo + gr * (hi - lo);
            sd = q_at(d);
        }
    }
    const Sample& top = sc.dynamic_pressure > sd.dynamic_pressure ? sc : sd;
    if (top.dynamic_pressure > rec.f.max_q) {
        rec.f.max_q = top.dynamic_pressure;
        rec.f.max_q_time = top.t;
        rec.f.max_q_mach = top.mach;
    }
}

bool run_phase_inner(const Vehicle& v, const Thrusting& th, Phase phase, double& t, Y& y, const Options& opt,
                     const std::function<double(double, const Y&)>& event, double t_end, Recorder& rec,
                     std::vector<std::pair<double, Y>>& pts) {
    rec.add(evaluate(t, y, v, th, phase).s);
    pts.emplace_back(t, y);
    double g_prev = event ? event(t, y) : 1.0;
    while (true) {
        const double tn = std::min(t + opt.sample, t_end);
        const auto r = step(v, th, phase, t, y, tn, opt);
        if (!r.ok) {
            rec.f.error = std::string(to_string(phase)) + ": " + r.error;
            return false;
        }
        const double g_new = event ? event(tn, r.y) : 1.0;
        if (event && g_prev > 0.0 && g_new <= 0.0) {
            // Illinois on [t, tn], re-integrating from (t, y) to each trial time.
            double ta = t;
            double tb = tn;
            double ga = g_prev;
            double gb = g_new;
            Y yb = r.y;
            int side = 0;
            for (int it = 0; it < 100 && tb - ta > 1e-10; ++it) {
                const double tc = (ta * gb - tb * ga) / (gb - ga);
                const auto rc = step(v, th, phase, t, y, tc, opt);
                const double gc = event(tc, rc.y);
                if (gc <= 0.0) {
                    tb = tc;
                    gb = gc;
                    yb = rc.y;
                    if (side == -1) ga *= 0.5;
                    side = -1;
                } else {
                    ta = tc;
                    ga = gc;
                    if (side == 1) gb *= 0.5;
                    side = 1;
                }
                if (gc == 0.0) break;
            }
            t = tb;
            y = yb;
            rec.add(evaluate(t, y, v, th, phase).s);
            pts.emplace_back(t, y);
            return true;
        }
        t = tn;
        y = r.y;
        g_prev = g_new;
        const Sample now = evaluate(t, y, v, th, phase).s;
        rec.add(now);
        pts.emplace_back(t, y);
        if (phase != Phase::Vertical && now.altitude < 0.0) {
            rec.f.error = std::string(to_string(phase)) + ": the trajectory hit the ground at t = " + std::to_string(t) + " s";
            return false;
        }
        if (t >= t_end) {
            if (event) {
                rec.f.error = std::string(to_string(phase)) + ": did not end by t = " + std::to_string(t_end) + " s";
                return false;
            }
            return true;
        }
    }
}

}  // namespace

double isp_at_pressure(double isp_sl, double isp_vac, double pressure) {
    return isp_vac - (isp_vac - isp_sl) * pressure / kSeaLevelPressure;
}

double Vehicle::liftoff_mass() const { return ship_stack() + booster.dry + booster.propellant; }
double Vehicle::ship_stack() const { return payload + ship.dry + ship.propellant; }
double Vehicle::booster_empty() const { return booster.dry + booster.reserve; }
double Vehicle::area() const { return std::numbers::pi * diameter * diameter / 4.0; }

double Vehicle::cd(double mach) const {
    if (mach <= cd_mach.front().first) return cd_mach.front().second;
    for (std::size_t i = 1; i < cd_mach.size(); ++i) {
        if (mach <= cd_mach[i].first) {
            const auto& [m0, c0] = cd_mach[i - 1];
            const auto& [m1, c1] = cd_mach[i];
            return c0 + (c1 - c0) * (mach - m0) / (m1 - m0);
        }
    }
    return cd_mach.back().second;
}

void Vehicle::validate() const {
    const auto need = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("ascent vehicle: ") + what);
    };
    need(payload >= 0.0, "payload must be >= 0");
    for (const StageSpec* s : {&booster, &ship}) {
        need(s->dry > 0.0 && s->propellant > 0.0, "stage dry mass and propellant must be > 0");
        need(s->reserve >= 0.0 && s->reserve < s->propellant, "reserve must be in [0, propellant)");
        need(s->isp_sl > 0.0 && s->isp_vac >= s->isp_sl, "need 0 < Isp_SL <= Isp_vac");
    }
    need(booster_tw > 1.0, "booster thrust-to-weight must be > 1 to lift off");
    need(ship_tw > 0.0 && max_accel_g > 0.0, "spacecraft thrust-to-weight and acceleration limit must be > 0");
    need(throttle_min >= 0.0 && throttle_min <= throttle_max && throttle_max > 0.0 && throttle_max <= 1.0,
         "need 0 <= throttle_min <= throttle_max <= 1 and throttle_max > 0");
    need(booster_tw * throttle_max > 1.0, "booster thrust-to-weight at maximum throttle must be > 1 to lift off");
    need(q_limit > 0.0, "q_limit must be > 0 (infinite: no limit)");
    need(diameter > 0.0, "diameter must be > 0");
    need(!cd_mach.empty(), "Cd table must not be empty");
    for (std::size_t i = 0; i < cd_mach.size(); ++i) {
        need(cd_mach[i].second >= 0.0, "Cd must be >= 0");
        need(i == 0 || cd_mach[i].first > cd_mach[i - 1].first, "Cd table Mach numbers must increase");
    }
}

void Mission::validate() const {
    const auto need = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("ascent mission: ") + what);
    };
    need(pitchover_speed > 0.0, "pitch-over trigger speed must be > 0");
    need(separation_delay >= 0.0 && separation_dv >= 0.0, "separation delay and impulse must be >= 0");
    need(staging_coast >= separation_delay, "staging coast must not end before separation");
    need(min_clearance >= 0.0 && ignition_max_q > 0.0 && max_ignition_wait >= 0.0,
         "need min_clearance >= 0, ignition_max_q > 0, max_ignition_wait >= 0");
    need(target_radius > earth::kRadius, "target radius must be above the Earth's surface");
}

const char* to_string(Phase p) {
    switch (p) {
        case Phase::Vertical: return "vertical";
        case Phase::PitchOver: return "pitch-over";
        case Phase::GravityTurn: return "gravity-turn";
        case Phase::Coast: return "coast";
        case Phase::IgnitionWait: return "ignition-wait";
        case Phase::Spacecraft: return "spacecraft";
    }
    return "?";
}

double launch_azimuth(const Mission& m) {
    const Pad p = make_pad(m);
    const double phi_c = std::asin(p.r.z / norm(p.r));
    const double s = std::cos(m.inclination_deg * kDeg) / std::cos(phi_c);
    const double az_i = std::asin(std::min(1.0, s));
    const double v_orb = std::sqrt(earth::kMu / m.target_radius);
    const double v_eq = earth::kRotationRate * std::hypot(p.r.x, p.r.y);
    return std::atan2(v_orb * std::sin(az_i) - v_eq, v_orb * std::cos(az_i));
}

Y pad_state(const Vehicle& v, const Mission& m) {
    const Pad p = make_pad(m);
    const Vec3 v0 = cross(Vec3{0.0, 0.0, earth::kRotationRate}, p.r);
    return {p.r.x, p.r.y, p.r.z, v0.x, v0.y, v0.z, v.liftoff_mass(), 0.0, 0.0, 0.0, 0.0};
}

Flight fly_booster(const Vehicle& v, const Mission& m, double kick_deg, const Options& opt, bool keep_log) {
    v.validate();
    m.validate();
    Flight f;
    Recorder rec{f, keep_log};
    const Pad p = make_pad(m);
    const double az = launch_azimuth(m);
    const double kick = kick_deg * kDeg;
    const Vec3 tilt = p.up * std::cos(kick) + (p.east * std::sin(az) + p.north * std::cos(az)) * std::sin(kick);
    const double w = earth::kRotationRate;

    double t = 0.0;
    Y y = pad_state(v, m);
    Thrusting boost{&v.booster, v.booster_tw * v.liftoff_mass() / v.booster.isp_sl, {}};

    boost.u = [&](double tt, const Y&, const Vec3&) { return rot_z(p.up, w * tt); };
    if (!run_phase(v, boost, Phase::Vertical, t, y, opt,
                   [&](double, const Y& yy) { return m.pitchover_speed - norm(air_velocity(yy)); }, 1000.0, rec)) {
        return f;
    }
    f.t_vertical = t;

    boost.u = [&](double tt, const Y&, const Vec3&) { return rot_z(tilt, w * tt); };
    if (!run_phase(v, boost, Phase::PitchOver, t, y, opt,
                   [&](double tt, const Y& yy) {
                       return dot(normalized(air_velocity(yy)), rot_z(p.up, w * tt)) - std::cos(kick);
                   },
                   1000.0, rec)) {
        return f;
    }
    f.t_pitchover = t;

    const double m_burnout = v.booster.dry + v.booster.reserve + v.ship_stack();
    boost.u = [](double, const Y&, const Vec3& vr) { return normalized(vr); };
    if (!run_phase(v, boost, Phase::GravityTurn, t, y, opt, [&](double, const Y& yy) { return yy[6] - m_burnout; },
                   1000.0, rec)) {
        return f;
    }
    f.t_burnout = t;  // MECO
    f.y_burnout = y;

    // Coast with the stages still together until separation (P18-08).
    const Thrusting coast{&v.ship, 0.0, {}};
    if (m.separation_delay > 0.0 &&
        !run_phase(v, coast, Phase::Coast, t, y, opt, nullptr, t + m.separation_delay, rec)) {
        return f;
    }

    // Separation: the stages part with relative speed separation_dv along the vehicle axis (v_rel
    // at zero angle of attack), momentum conserved. The change of the spacecraft's |v| is booked
    // as ideal dv, so the loss identity stays exact.
    f.t_separation = t;
    const double ms = v.ship_stack();
    const double mb = v.booster_empty();
    const Vec3 axis = normalized(air_velocity(y));
    Y ys = y;
    Y yb = y;
    ys[6] = ms;
    yb[6] = mb;
    const auto push = [&](Y& yy, double dv) {
        const double before = norm(vel(yy));
        const Vec3 nv = vel(yy) + axis * dv;
        yy[3] = nv.x;
        yy[4] = nv.y;
        yy[5] = nv.z;
        yy[7] += norm(nv) - before;
    };
    push(ys, m.separation_dv * mb / (ms + mb));
    push(yb, -m.separation_dv * ms / (ms + mb));
    f.y_separation = ys;
    f.y_booster_separation = yb;
    y = ys;
    const double t_sep = t;
    const auto booster_at = [&](double tt) {
        if (tt <= t_sep) return yb;
        return step(v, coast, Phase::Coast, t_sep, yb, tt, opt).y;
    };
    const auto clearance = [&](double tt, const Y& yy) { return norm(pos(yy) - pos(booster_at(tt))); };
    const auto q_of = [&](double tt, const Y& yy) { return evaluate(tt, yy, v, coast, Phase::Coast).s.dynamic_pressure; };

    // Coast to the planned ignition time.
    const double planned = std::max(t_sep, f.t_burnout + m.staging_coast);
    f.t_planned_ignition = planned;
    if (planned > t && !run_phase(v, coast, Phase::Coast, t, y, opt, nullptr, planned, rec)) return f;

    // Ignition only when its conditions hold (P18-08): never forced.
    const auto unmet = [&](double tt, const Y& yy) {
        return std::max((m.min_clearance - clearance(tt, yy)) / std::max(m.min_clearance, 1.0),
                        (q_of(tt, yy) - m.ignition_max_q) / m.ignition_max_q);
    };
    if (unmet(t, y) > 0.0) {
        if (!run_phase(v, coast, Phase::IgnitionWait, t, y, opt, unmet, planned + m.max_ignition_wait, rec)) {
            char msg[256];
            std::snprintf(msg, sizeof msg,
                          "spacecraft ignition conditions not met within %.3g s of the planned time: clearance %.3f m "
                          "(needs >= %.3f m), dynamic pressure %.1f Pa (needs <= %.1f Pa)",
                          m.max_ignition_wait, clearance(t, y), m.min_clearance, q_of(t, y), m.ignition_max_q);
            f.error = msg;
            return f;
        }
    }
    f.t_ignition = t;
    f.y_ignition = y;
    f.y_booster_ignition = booster_at(t);
    f.clearance_at_ignition = clearance(t, y);
    f.q_at_ignition = q_of(t, y);
    f.ok = true;
    return f;
}

Flight fly_spacecraft(const Vehicle& v, const Mission& m, const Steering& s, const Options& opt,
                      const Flight& booster, bool keep_log) {
    (void)m;
    Flight f = booster;
    f.ok = false;
    if (!booster.ok) {
        f.error = "booster flight failed: " + booster.error;
        return f;
    }
    if (!keep_log) f.log.clear();
    // A burn cannot last longer than all the propellant at the lowest flow the throttle can reach
    // (the acceleration limit at the empty mass): longer requests come from a diverging Newton step.
    const double mdot_full = v.ship_tw * v.ship_stack() / v.ship.isp_vac;
    const double t_max = v.ship.propellant / std::min(mdot_full, v.max_accel_g * (v.payload + v.ship.dry) / v.ship.isp_vac);
    if (!(s.t_cut > 0.0 && s.t_cut <= t_max)) {
        f.error = "spacecraft: cutoff time outside (0, " + std::to_string(t_max) + "] s";
        return f;
    }
    Recorder rec{f, keep_log};
    double t = booster.t_ignition;
    Y y = booster.y_ignition;
    const double t_ign = t;
    Thrusting ship{&v.ship, v.ship_tw * v.ship_stack() / v.ship.isp_vac, {}};
    ship.u = [&](double tt, const Y& yy, const Vec3&) {
        const Vec3 r = pos(yy);
        const Vec3 rh = normalized(r);
        const Vec3 nh = normalized(cross(r, vel(yy)));
        const Vec3 eh = cross(nh, rh);
        const double th = std::atan(s.a + s.b * (tt - t_ign));
        return (eh * std::cos(s.psi) + nh * std::sin(s.psi)) * std::cos(th) + rh * std::sin(th);
    };
    rec.add(evaluate(t, y, v, ship, Phase::Spacecraft).s);
    // Burn to the cutoff time, or stop when the propellant is gone (then the flight fails).
    const double empty = v.payload + v.ship.dry;
    const double t_end = t_ign + s.t_cut;
    while (t < t_end) {
        const double tn = std::min(t + opt.sample, t_end);
        const auto r = step(v, ship, Phase::Spacecraft, t, y, tn, opt);
        if (!r.ok) {
            f.error = std::string("spacecraft: ") + r.error;
            return f;
        }
        if (!(r.y[6] > empty)) {
            f.error = "spacecraft: ran out of propellant before cutoff";
            return f;
        }
        t = tn;
        y = r.y;
        const Sample now = evaluate(t, y, v, ship, Phase::Spacecraft).s;
        rec.add(now);
        if (now.altitude < 0.0) {
            f.error = "spacecraft: the trajectory hit the ground at t = " + std::to_string(t) + " s";
            return f;
        }
    }
    f.t_cutoff = t;
    f.y_cutoff = y;
    // Constraints (P18-04): judged on the whole flight, reported, never hidden.
    f.violations.clear();
    char msg[256];
    if (f.max_accel_g > v.max_accel_g * (1.0 + 1e-9)) {
        std::snprintf(msg, sizeof msg,
                      "thrust acceleration %.4f g above the %.4f g limit (throttle range %.2f to %.2f cannot hold it)",
                      f.max_accel_g, v.max_accel_g, v.throttle_min, v.throttle_max);
        f.violations.emplace_back(msg);
    }
    if (f.max_q > v.q_limit) {
        std::snprintf(msg, sizeof msg, "dynamic pressure %.1f Pa above the %.1f Pa limit (no throttle bucket is modelled)",
                      f.max_q, v.q_limit);
        f.violations.emplace_back(msg);
    }
    f.ok = true;
    return f;
}

Flight fly(const Vehicle& v, const Mission& m, const Steering& s, const Options& opt, bool keep_log) {
    return fly_spacecraft(v, m, s, opt, fly_booster(v, m, s.kick_deg, opt, keep_log), keep_log);
}

std::array<double, 4> orbit_errors(const Y& y, const Mission& m) {
    const Vec3 r = pos(y);
    const Vec3 vv = vel(y);
    const double rn = norm(r);
    const double vn = norm(vv);
    const Vec3 h = cross(r, vv);
    return {(rn - m.target_radius) / 1e3, std::asin(dot(r, vv) / (rn * vn)) / kDeg,
            vn - std::sqrt(earth::kMu / m.target_radius), std::acos(h.z / norm(h)) / kDeg - m.inclination_deg};
}

double margin(const Vehicle& v, const Y& y_cutoff) { return y_cutoff[6] - v.payload - v.ship.dry - v.ship.reserve; }

namespace {

// Linear 4x4 solve by Gaussian elimination with partial pivoting; false if singular.
bool solve4(std::array<std::array<double, 4>, 4> a, std::array<double, 4> b, std::array<double, 4>& x) {
    for (std::size_t c = 0; c < 4; ++c) {
        std::size_t piv = c;
        for (std::size_t r = c + 1; r < 4; ++r) {
            if (std::abs(a[r][c]) > std::abs(a[piv][c])) piv = r;
        }
        if (std::abs(a[piv][c]) < 1e-300) return false;
        std::swap(a[piv], a[c]);
        std::swap(b[piv], b[c]);
        for (std::size_t r = c + 1; r < 4; ++r) {
            const double k = a[r][c] / a[c][c];
            for (std::size_t j = c; j < 4; ++j) a[r][j] -= k * a[c][j];
            b[r] -= k * b[c];
        }
    }
    for (std::size_t i = 4; i-- > 0;) {
        double s = b[i];
        for (std::size_t j = i + 1; j < 4; ++j) s -= a[i][j] * x[j];
        x[i] = s / a[i][i];
    }
    return true;
}

double err_norm(const std::array<double, 4>& e) {
    // Scaled so that each converged tolerance counts as 1.
    const std::array<double, 4> tol{1e-4, 1e-6, 1e-4, 1e-6};
    double s = 0.0;
    for (std::size_t i = 0; i < 4; ++i) s = std::max(s, std::abs(e[i]) / tol[i]);
    return s;
}

std::array<double, 4> as_x(const Steering& s) { return {s.a, s.b, s.psi, s.t_cut}; }
Steering from_x(double kick, const std::array<double, 4>& x) { return {kick, x[0], x[1], x[2], x[3]}; }

}  // namespace

static Solution solve_for_kick_impl(const Vehicle& v, const Mission& m, const Options& opt, const Steering& guess) {
    Solution sol;
    const double kick = guess.kick_deg;
    // The booster's flight does not depend on the spacecraft steering: fly it once, then the
    // spacecraft from its ignition state for each trial.
    const Flight booster = fly_booster(v, m, kick, opt, false);
    if (!booster.ok) {
        sol.error = "booster: " + booster.error;
        return sol;
    }
    const auto ship_only = [&](const std::array<double, 4>& x, std::array<double, 4>& err, Flight& out) {
        out = fly_spacecraft(v, m, from_x(kick, x), opt, booster, false);
        if (!out.ok) return false;
        err = orbit_errors(out.y_cutoff, m);
        return true;
    };
    std::array<double, 4> x = as_x(guess);
    std::array<double, 4> e{};
    Flight fl;
    if (!ship_only(x, e, fl)) {
        sol.error = "first guess failed: " + fl.error;
        return sol;
    }
    const std::array<double, 4> h{1e-5, 1e-7, 1e-6, 1e-3};
    for (int it = 0; it < 40; ++it) {
        if (err_norm(e) < 1.0) {
            sol.ok = true;
            sol.steering = from_x(kick, x);
            sol.flight = fl;
            sol.errors = e;
            sol.margin = margin(v, fl.y_cutoff);
            Candidate c{kick, true, false, sol.margin, ""};
            for (const auto& viol : fl.violations) c.reason += (c.reason.empty() ? "" : "; ") + viol;
            if (sol.margin < 0.0) {
                char msg[128];
                std::snprintf(msg, sizeof msg, "propellant: %.1f kg short of the spacecraft's reserve", -sol.margin);
                c.reason += (c.reason.empty() ? "" : "; ") + std::string(msg);
            }
            c.feasible = c.reason.empty();
            sol.candidates = {c};
            return sol;
        }
        std::array<std::array<double, 4>, 4> jac{};
        for (std::size_t j = 0; j < 4; ++j) {
            auto xp = x;
            xp[j] += h[j];
            std::array<double, 4> ep{};
            Flight fp;
            if (!ship_only(xp, ep, fp)) {
                sol.error = "Jacobian flight failed: " + fp.error;
                return sol;
            }
            for (std::size_t i = 0; i < 4; ++i) jac[i][j] = (ep[i] - e[i]) / h[j];
        }
        std::array<double, 4> dx{};
        if (!solve4(jac, {-e[0], -e[1], -e[2], -e[3]}, dx)) {
            sol.error = "singular guidance Jacobian";
            return sol;
        }
        double lam = 1.0;
        std::array<double, 4> xn{};
        std::array<double, 4> en{};
        Flight fn;
        bool accepted = false;
        while (lam > 1e-3) {
            for (std::size_t i = 0; i < 4; ++i) xn[i] = x[i] + lam * dx[i];
            if (ship_only(xn, en, fn) && (err_norm(en) < err_norm(e) || lam < 0.1)) {
                accepted = true;
                break;
            }
            lam *= 0.5;
        }
        if (!accepted) {
            sol.error = "guidance did not converge (Newton step failed to reduce the orbit errors)";
            return sol;
        }
        x = xn;
        e = en;
        fl = fn;
    }
    sol.error = "spacecraft guidance did not converge in 40 iterations";
    return sol;
}

Solution solve_for_kick(const Vehicle& v, const Mission& m, const Options& opt, const Steering& guess) {
    Solution sol = solve_for_kick_impl(v, m, opt, guess);
    if (sol.candidates.empty()) sol.candidates = {Candidate{guess.kick_deg, false, false, 0.0, sol.error}};
    sol.kick_evaluations = 1;
    return sol;
}

Steering first_guess(const Vehicle& v) {
    // Burn time: the ascent propellant at full flow, less 5 % (the throttle only lengthens it).
    const double mdot = v.ship_tw * v.ship_stack() / v.ship.isp_vac;
    return {3.0, 0.45, -1.5e-3, 0.0, 0.95 * (v.ship.propellant - v.ship.reserve) / mdot};
}

Solution solve(const Vehicle& v, const Mission& m, const Options& opt) {
    if (!(opt.kick_min > 0.0 && opt.kick_max >= opt.kick_min && opt.kick_step > 0.0 && opt.kick_tol > 0.0)) {
        throw std::invalid_argument("ascent kick search: need 0 < kick_min <= kick_max, kick_step > 0, kick_tol > 0");
    }
    std::vector<Candidate> all;
    Steering warm = first_guess(v);
    const auto at = [&](double kick) {
        Steering g = warm;
        g.kick_deg = kick;
        Solution s = solve_for_kick(v, m, opt, g);
        if (s.ok) warm = s.steering;  // warm-start the next kick from the last converged one
        all.push_back(s.candidates.front());
        return s;
    };
    const auto value = [](const Solution& s) {
        return s.ok && s.candidates.front().feasible ? s.margin : -std::numeric_limits<double>::infinity();
    };

    // Deterministic grid, warm-started in order.
    std::vector<double> kicks;
    for (int i = 0;; ++i) {
        const double k = opt.kick_min + i * opt.kick_step;
        if (k > opt.kick_max + 1e-9) break;
        kicks.push_back(k);
    }
    std::vector<Solution> grid;
    for (const double k : kicks) grid.push_back(at(k));
    // Continuation: a kick whose guidance did not converge is retried from a converged
    // neighbour's steering, sweeping up then down, until nothing changes (deterministic; every
    // attempt is a candidate).
    for (bool changed = true; changed;) {
        changed = false;
        for (int dir : {+1, -1}) {
            const int n = static_cast<int>(grid.size());
            for (int j = dir > 0 ? 1 : n - 2; j >= 0 && j < n; j += dir) {
                const auto i = static_cast<std::size_t>(j);
                const auto from = static_cast<std::size_t>(j - dir);
                if (grid[i].ok || !grid[from].ok) continue;
                warm = grid[from].steering;
                Solution s = at(kicks[i]);
                if (s.ok) {
                    grid[i] = s;
                    changed = true;
                }
            }
        }
    }
    Solution best;
    double best_kick = 0.0;
    for (std::size_t i = 0; i < grid.size(); ++i) {
        if (value(grid[i]) > value(best)) {
            best = grid[i];
            best_kick = kicks[i];
        }
    }
    if (value(best) == -std::numeric_limits<double>::infinity()) {
        Solution none;
        none.error = "no feasible trajectory for kick angles " + std::to_string(opt.kick_min) + " to " +
                     std::to_string(opt.kick_max) + " deg (every candidate's reason is listed)";
        none.candidates = all;
        none.kick_evaluations = static_cast<int>(all.size());
        return none;
    }
    std::string warning;
    if (best_kick <= opt.kick_min + 1e-9 || best_kick >= opt.kick_max - 1e-9) {
        warning = "the best kick (" + std::to_string(best_kick) +
                  " deg) is on the edge of the searched range: a better one may lie outside it; widen the range";
    }
    // Golden-section search for the largest feasible margin around the best grid point.
    const double gr = (std::sqrt(5.0) - 1.0) / 2.0;
    double lo = std::max(opt.kick_min, best_kick - opt.kick_step);
    double hi = std::min(opt.kick_max, best_kick + opt.kick_step);
    warm = best.steering;
    double c = hi - gr * (hi - lo);
    double d = lo + gr * (hi - lo);
    Solution sc = at(c);
    Solution sd = at(d);
    while (hi - lo > opt.kick_tol) {
        if (value(sc) > value(sd)) {
            hi = d;
            d = c;
            sd = sc;
            c = hi - gr * (hi - lo);
            warm = sd.ok ? sd.steering : warm;
            sc = at(c);
        } else {
            lo = c;
            c = d;
            sc = sd;
            d = lo + gr * (hi - lo);
            warm = sc.ok ? sc.steering : warm;
            sd = at(d);
        }
    }
    for (const Solution* s : {&sc, &sd}) {
        if (value(*s) > value(best)) best = *s;
    }
    best.candidates = all;
    best.kick_evaluations = static_cast<int>(all.size());
    best.warning = warning;
    return best;
}

std::array<Gate, 3> evaluate_gates(const Vehicle& v, const Mission& m, const Solution& s, double sizing_losses) {
    std::array<Gate, 3> g{Gate{"AV-1", false, ""}, Gate{"AV-2", false, ""}, Gate{"AV-3", false, ""}};
    char buf[512];
    const Flight& f = s.flight;
    // AV-1: orbit insertion within the tolerances.
    bool inserted = s.ok && f.ok;
    if (inserted) {
        for (std::size_t i = 0; i < 4; ++i) inserted = inserted && std::abs(s.errors[i]) <= kInsertionTolerance[i];
    }
    std::snprintf(buf, sizeof buf,
                  "radius %.3g m (tol %.3g), flight-path angle %.3g deg (tol %.3g), speed %.3g m/s (tol %.3g), "
                  "inclination %.3g deg (tol %.3g)",
                  s.errors[0] * 1e3, kInsertionTolerance[0] * 1e3, s.errors[1], kInsertionTolerance[1], s.errors[2],
                  kInsertionTolerance[2], s.errors[3], kInsertionTolerance[3]);
    g[0].pass = inserted;
    g[0].detail = inserted ? buf : (s.ok ? std::string("outside tolerance: ") + buf : "not reached: " + s.error);
    // AV-2: the sized vehicle does it within every constraint, with propellant above the reserve.
    std::string why;
    for (const auto& viol : f.violations) why += (why.empty() ? "" : "; ") + viol;
    if (inserted && s.margin < 0.0) why += (why.empty() ? "" : "; ") + std::string("margin below zero");
    g[1].pass = inserted && why.empty() && s.margin >= 0.0;
    std::snprintf(buf, sizeof buf,
                  "margin %.1f kg; max thrust acceleration %.6f g (limit %.3f); min throttle %.4f (range %.2f to %.2f); "
                  "max q %.1f Pa; ignition after %.3f s wait, clearance %.3f m, q %.1f Pa",
                  s.margin, f.max_accel_g, v.max_accel_g, f.min_throttle, v.throttle_min, v.throttle_max, f.max_q,
                  f.t_ignition - f.t_planned_ignition, f.clearance_at_ignition, f.q_at_ignition);
    g[1].detail = std::string(buf) + (why.empty() ? "" : " | FAILS: " + why);
    // AV-3: the loss accounting closes, and the flown losses are within the sizing's assumption.
    const Y y0 = pad_state(v, m);
    const double v0 = std::hypot(y0[3], y0[4], y0[5]);
    const double v1 = std::hypot(f.y_cutoff[3], f.y_cutoff[4], f.y_cutoff[5]);
    const double total = f.gravity_loss() + f.drag_loss() + f.steering_loss();
    const double residual = std::abs(f.ideal_dv() - total - (v1 - v0));
    const bool closes = residual <= 1e-4 && f.gravity_loss() > 0.0 && f.drag_loss() >= 0.0 && f.steering_loss() >= 0.0;
    const bool given = !std::isnan(sizing_losses);
    g[2].pass = inserted && closes && given && total <= sizing_losses;
    std::snprintf(buf, sizeof buf, "flown losses %.1f m/s (gravity %.1f, drag %.1f, steering %.1f); identity residual %.2e m/s; "
                  "sizing assumed %.1f m/s",
                  total, f.gravity_loss(), f.drag_loss(), f.steering_loss(), residual, sizing_losses);
    g[2].detail = std::string(buf) + (!given ? " | NOT EVALUATED: sizing losses not given"
                                      : (!closes ? " | FAILS: loss accounting does not close"
                                         : (total > sizing_losses ? " | FAILS: flown losses exceed the sizing assumption (re-size)" : "")));
    return g;
}

}  // namespace vtvl::orbit::ascent
