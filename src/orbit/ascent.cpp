// ascent.cpp - see ascent.hpp (Phase 18, revised 18b and 18c).
#include "orbit/ascent.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include "core/sha256.hpp"
#include "orbit/dop853.hpp"
#include "orbit/elements.hpp"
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

double omega(const Options& o) { return o.earth_rotation ? earth::kRotationRate : 0.0; }

Vec3 air_velocity(const Y& y, const Options& o) { return vel(y) - cross(Vec3{0.0, 0.0, omega(o)}, pos(y)); }

double height(const Y& y) { return ecef_to_geodetic(pos(y)).h; }  // independent of the rotation about z

// J2 gravity, written out (the same model as propagator.hpp G1); switches for L4 tests only.
Vec3 gravity(const Vec3& r, const Options& o) {
    if (!o.gravity) return {0.0, 0.0, 0.0};
    const double rr = norm(r);
    const double c = o.j2 ? 1.5 * earth::kJ2 * (earth::kRadius / rr) * (earth::kRadius / rr) : 0.0;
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

Eval evaluate(double t, const Y& y, const Vehicle& v, const Thrusting& th, Phase phase, const Options& o) {
    const Vec3 r = pos(y);
    const Vec3 vv = vel(y);
    const double m = y[6];
    const double z = height(y);
    world::AtmosphereState atm{};
    if (o.atmosphere) atm = world::ussa1976_state(z, kUssaR0);
    const Vec3 v_rel = air_velocity(y, o);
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
    const Vec3 g = gravity(r, o);
    const double a_t = f / m;
    const Vec3 acc = g + u * a_t + a_drag;
    const double vn = norm(vv);
    const Vec3 vh = vn > 0.0 ? vv / vn : Vec3{0.0, 0.0, 0.0};

    Eval e;
    e.dy = {vv.x, vv.y, vv.z, acc.x, acc.y, acc.z, -thr * th.mdot_max, a_t, -dot(g, vh), -dot(a_drag, vh),
            a_t * (1.0 - dot(u, vh))};
    const double rn = norm(r);
    const double fpa = vn > 0.0 ? std::asin(std::clamp(dot(r, vv) / (rn * vn), -1.0, 1.0)) / kDeg : 0.0;
    e.s = Sample{t, phase, z, vn, vr, fpa, m, thr, f, a_t / kG0, 0.5 * atm.density_kg_m3 * vr * vr, mach, isp};
    return e;
}

// Everything one flight needs: inputs, the record being written, and whether to keep a log.
struct Ctx {
    const Vehicle& v;
    const Options& o;
    Flight& f;
    bool keep;
};

// One integration from (t0, y0) to t1, counted into the flight's totals. The step limit is
// ceil(max_steps_per_second * (t1 - t0)), at least 3 (one accepted step and two rejections, for the
// very short integrations of event location) (P18-10).
IntegrationResult<11> step(Ctx& c, const Thrusting& th, Phase phase, double t0, const Y& y0, double t1) {
    IntegrationOptions io;
    io.rtol = c.o.rtol;
    io.atol = c.o.atol;
    io.max_steps = std::max(3L, static_cast<long>(std::ceil(c.o.max_steps_per_second * std::abs(t1 - t0))));
    auto r = integrate_dop853<11>([&](double t, const Y& y) { return evaluate(t, y, c.v, th, phase, c.o).dy; }, t0,
                                  y0, t1, io);
    c.f.steps += r.steps;
    c.f.rejected += r.rejected;
    c.f.evaluations += r.evaluations;
    if (!r.ok && r.steps + r.rejected >= io.max_steps) r.error = "step limit exceeded";
    return r;
}

void add_sample(Ctx& c, const Sample& s) {
    if (s.dynamic_pressure > c.f.max_q) {
        c.f.max_q = s.dynamic_pressure;
        c.f.max_q_time = s.t;
        c.f.max_q_mach = s.mach;
    }
    c.f.max_accel_g = std::max(c.f.max_accel_g, s.accel_g);
    if (s.thrust > 0.0) c.f.min_throttle = std::min(c.f.min_throttle, s.throttle);
    if (c.keep) c.f.log.push_back(s);
}

// Record why the flight ended (P18-10). Returns false, for `return terminate(...)` in phases.
bool terminate(Ctx& c, Termination why, Phase phase, double t, const Y& y, const std::string& message) {
    c.f.termination = why;
    c.f.termination_phase = phase;
    c.f.termination_time = t;
    c.f.termination_state = y;
    c.f.termination_height = height(y);
    c.f.error = std::string(to_string(phase)) + ": " + message;
    return false;
}

bool integration_failed(Ctx& c, Phase phase, double t, const Y& y, const IntegrationResult<11>& r) {
    const bool limit = r.error == "step limit exceeded";
    char msg[200];
    std::snprintf(msg, sizeof msg, "%s at t = %.6f s (limit %.0f steps per second)",
                  limit ? "integration step limit exceeded" : ("integration failed: " + r.error).c_str(), t,
                  c.o.max_steps_per_second);
    return terminate(c, limit ? Termination::StepLimitExceeded : Termination::IntegrationFailed, phase, t, y, msg);
}

using EventFn = std::function<double(double, const Y&)>;

// An event that ends the flight when it falls through zero.
struct FailureEvent {
    EventFn g;
    Termination why;
    std::string what;
};

// Locate where g falls through zero in [t, tn] (g(t) > 0 >= g(tn)) to 1e-10 s by the Illinois
// method, re-integrating from (t, y) to each trial time.
std::pair<double, Y> locate(Ctx& c, const Thrusting& th, Phase phase, double t, const Y& y, double tn, const Y& yn,
                            double ga, double gb, const EventFn& g) {
    double ta = t;
    double tb = tn;
    Y yb = yn;
    int side = 0;
    for (int it = 0; it < 100 && tb - ta > 1e-10; ++it) {
        const double tc = (ta * gb - tb * ga) / (gb - ga);
        const auto rc = step(c, th, phase, t, y, tc);
        const double gc = g(tc, rc.y);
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
    return {tb, yb};
}

// The sampled peak of a quantity in a phase, if interior, refined by golden-section search on
// [t_(k-1), t_(k+1)] (re-integrating from the stored state at t_(k-1)) to 1e-6 s.
Sample refine_peak(Ctx& c, const Thrusting& th, Phase phase, const std::vector<std::pair<double, Y>>& pts,
                   const std::function<double(const Sample&)>& metric, bool& found) {
    found = false;
    if (pts.size() < 3) return {};
    std::size_t k = 0;
    double best = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const double q = metric(evaluate(pts[i].first, pts[i].second, c.v, th, phase, c.o).s);
        if (q > best) {
            best = q;
            k = i;
        }
    }
    if (k == 0 || k + 1 == pts.size() || best <= 0.0) return {};
    const double t0 = pts[k - 1].first;
    const Y& y0 = pts[k - 1].second;
    const auto at = [&](double tt) { return evaluate(tt, step(c, th, phase, t0, y0, tt).y, c.v, th, phase, c.o).s; };
    const double gr = (std::sqrt(5.0) - 1.0) / 2.0;
    double lo = t0;
    double hi = pts[k + 1].first;
    double cc = hi - gr * (hi - lo);
    double d = lo + gr * (hi - lo);
    Sample sc = at(cc);
    Sample sd = at(d);
    while (hi - lo > 1e-6) {
        if (metric(sc) > metric(sd)) {
            hi = d;
            d = cc;
            sd = sc;
            cc = hi - gr * (hi - lo);
            sc = at(cc);
        } else {
            lo = cc;
            cc = d;
            sc = sd;
            d = lo + gr * (hi - lo);
            sd = at(d);
        }
    }
    found = true;
    return metric(sc) > metric(sd) ? sc : sd;
}

void refine_peaks(Ctx& c, const Thrusting& th, Phase phase, const std::vector<std::pair<double, Y>>& pts) {
    bool found = false;
    const Sample q = refine_peak(c, th, phase, pts, [](const Sample& s) { return s.dynamic_pressure; }, found);
    if (found && q.dynamic_pressure > c.f.max_q) {
        c.f.max_q = q.dynamic_pressure;
        c.f.max_q_time = q.t;
        c.f.max_q_mach = q.mach;
    }
    if (th.mdot_max > 0.0) {
        const Sample a = refine_peak(c, th, phase, pts, [](const Sample& s) { return s.accel_g; }, found);
        if (found) c.f.max_accel_g = std::max(c.f.max_accel_g, a.accel_g);
    }
}

// Fly a phase from (t, y):
//  - until `end` (if given) falls through zero: the phase ends normally (true);
//  - or until t_end: without `end`, the phase ends normally there; with `end`, the flight fails
//    with PHASE_EVENT_NOT_REACHED (`not_reached` overrides that reason and message);
//  - or until a failure event falls through zero (the ascent ground rule in phases where it
//    applies, and `failures`): the flight fails with that event's reason.
// When several events fall in the same interval, the earliest wins.
bool run_phase(Ctx& c, const Thrusting& th, Phase phase, double& t, Y& y, const EventFn& end, double t_end,
               std::vector<FailureEvent> failures = {},
               const std::pair<Termination, std::function<std::string(double, const Y&)>>* not_reached = nullptr) {
    if (ground_rule_applies(phase)) {
        const double h_ref = c.v.ground_ref_offset;
        failures.push_back({[h_ref](double, const Y& yy) { return height(yy) - h_ref; }, Termination::GroundImpact,
                            "the trajectory reached the ground"});
    }
    std::vector<std::pair<double, Y>> pts;
    add_sample(c, evaluate(t, y, c.v, th, phase, c.o).s);
    pts.emplace_back(t, y);
    double end_prev = end ? end(t, y) : 1.0;
    std::vector<double> fail_prev;
    for (const auto& fe : failures) {
        fail_prev.push_back(fe.g(t, y));
        if (fail_prev.back() <= 0.0) {  // already there when the phase starts (e.g. armed below h_ref)
            char msg[160];
            std::snprintf(msg, sizeof msg, "%s at t = %.6f s (at the start of the phase)", fe.what.c_str(), t);
            return terminate(c, fe.why, phase, t, y, msg);
        }
    }
    while (true) {
        const double tn = std::min(t + c.o.sample, t_end);
        const auto r = step(c, th, phase, t, y, tn);
        if (!r.ok) return integration_failed(c, phase, t, y, r);
        // Which events fall through zero in this interval, and where.
        double best_t = std::numeric_limits<double>::infinity();
        Y best_y{};
        int which = -2;  // -1: the phase's end event; i >= 0: failures[i]
        if (end) {
            const double gn = end(tn, r.y);
            if (end_prev > 0.0 && gn <= 0.0) {
                auto [te, ye] = locate(c, th, phase, t, y, tn, r.y, end_prev, gn, end);
                best_t = te;
                best_y = ye;
                which = -1;
            }
            end_prev = gn;
        }
        for (std::size_t i = 0; i < failures.size(); ++i) {
            const double gn = failures[i].g(tn, r.y);
            if (fail_prev[i] > 0.0 && gn <= 0.0) {
                auto [te, ye] = locate(c, th, phase, t, y, tn, r.y, fail_prev[i], gn, failures[i].g);
                if (te < best_t) {
                    best_t = te;
                    best_y = ye;
                    which = static_cast<int>(i);
                }
            }
            fail_prev[i] = gn;
        }
        if (which != -2) {
            t = best_t;
            y = best_y;
            add_sample(c, evaluate(t, y, c.v, th, phase, c.o).s);
            pts.emplace_back(t, y);
            if (which >= 0) {
                const auto& fe = failures[static_cast<std::size_t>(which)];
                char msg[160];
                std::snprintf(msg, sizeof msg, "%s at t = %.6f s", fe.what.c_str(), t);
                return terminate(c, fe.why, phase, t, y, msg);
            }
            refine_peaks(c, th, phase, pts);
            return true;
        }
        t = tn;
        y = r.y;
        add_sample(c, evaluate(t, y, c.v, th, phase, c.o).s);
        pts.emplace_back(t, y);
        if (t >= t_end) {
            if (end) {
                if (not_reached) return terminate(c, not_reached->first, phase, t, y, not_reached->second(t, y));
                return terminate(c, Termination::PhaseEventNotReached, phase, t, y,
                                 "the phase's ending event did not occur by t = " + std::to_string(t_end) + " s");
            }
            refine_peaks(c, th, phase, pts);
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
    need(std::isfinite(payload) && payload >= 0.0, "payload must be >= 0");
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
    need(std::isfinite(ground_ref_offset) && ground_ref_offset >= 0.0, "ground reference offset must be >= 0");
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
    need(latitude_deg > -90.0 && latitude_deg < 90.0, "latitude must be in (-90, 90) deg");
    need(inclination_deg >= 0.0 && inclination_deg <= 180.0, "inclination must be in [0, 180] deg");
    need(pitchover_speed > 0.0, "pitch-over trigger speed must be > 0");
    need(separation_delay >= 0.0 && separation_dv >= 0.0, "separation delay and impulse must be >= 0");
    need(staging_coast >= separation_delay, "staging coast must not end before separation");
    need(min_clearance >= 0.0 && ignition_max_q > 0.0 && max_ignition_wait >= 0.0,
         "need min_clearance >= 0, ignition_max_q > 0, max_ignition_wait >= 0");
    need(target_radius > earth::kRadius, "target radius must be above the Earth's surface");
}

void Options::validate() const {
    const auto need = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("ascent options: ") + what);
    };
    need(rtol > 0.0 && atol > 0.0 && sample > 0.0, "rtol, atol and the sample interval must be > 0");
    need(max_steps_per_second >= 1.0, "max_steps_per_second must be >= 1");
    need(tolerance_scale > 0.0, "tolerance_scale must be > 0");
    need(kick_min > 0.0 && kick_max > kick_min && kick_step > 0.0 && kick_tol > 0.0,
         "kick search: need 0 < kick_min < kick_max, kick_step > 0, kick_tol > 0");
}

const char* to_string(Phase p) {
    switch (p) {
        case Phase::Vertical: return "vertical";
        case Phase::PitchOver: return "pitch-over";
        case Phase::GravityTurn: return "gravity-turn";
        case Phase::Coast: return "coast";
        case Phase::IgnitionWait: return "ignition-wait";
        case Phase::Spacecraft: return "spacecraft";
        case Phase::Landing: return "landing";
    }
    return "?";
}

bool ground_rule_applies(Phase p) { return p != Phase::Vertical && p != Phase::Landing; }

const char* to_string(Termination t) {
    switch (t) {
        case Termination::None: return "NONE";
        case Termination::Cutoff: return "CUTOFF";
        case Termination::GroundImpact: return "GROUND_IMPACT";
        case Termination::StepLimitExceeded: return "STEP_LIMIT_EXCEEDED";
        case Termination::PropellantDepleted: return "PROPELLANT_DEPLETED";
        case Termination::IgnitionConditionsNotMet: return "IGNITION_CONDITIONS_NOT_MET";
        case Termination::PhaseEventNotReached: return "PHASE_EVENT_NOT_REACHED";
        case Termination::IntegrationFailed: return "INTEGRATION_FAILED";
        case Termination::InvalidInput: return "INVALID_INPUT";
    }
    return "?";
}

double launch_azimuth(const Mission& m, const Options& opt) {
    const Pad p = make_pad(m);
    const double phi_c = std::asin(p.r.z / norm(p.r));
    const double s = std::cos(m.inclination_deg * kDeg) / std::cos(phi_c);
    const double az_i = std::asin(std::min(1.0, s));
    const double v_orb = std::sqrt(earth::kMu / m.target_radius);
    const double v_eq = omega(opt) * std::hypot(p.r.x, p.r.y);
    return std::atan2(v_orb * std::sin(az_i) - v_eq, v_orb * std::cos(az_i));
}

Y pad_state(const Vehicle& v, const Mission& m, const Options& opt) {
    const Pad p = make_pad(m);
    const Vec3 v0 = cross(Vec3{0.0, 0.0, omega(opt)}, p.r);
    return {p.r.x, p.r.y, p.r.z, v0.x, v0.y, v0.z, v.liftoff_mass(), 0.0, 0.0, 0.0, 0.0};
}

Y fly_fixed(const Vehicle& v, const Options& opt, const StageSpec& stage, double mdot, const Vec3& u, const Y& y0,
            double t0, double t1) {
    Flight scratch;
    Ctx c{v, opt, scratch, false};
    Thrusting th{&stage, mdot, [u](double, const Y&, const Vec3&) { return u; }};
    const auto r = step(c, th, Phase::Spacecraft, t0, y0, t1);
    if (!r.ok) throw std::runtime_error("fly_fixed: " + r.error);
    return r.y;
}

Flight fly_booster(const Vehicle& v, const Mission& m, double kick_deg, const Options& opt, bool keep_log) {
    v.validate();
    m.validate();
    opt.validate();
    Flight f;
    Ctx c{v, opt, f, keep_log};
    const Pad p = make_pad(m);
    const double az = launch_azimuth(m, opt);
    const double kick = kick_deg * kDeg;
    const Vec3 tilt = p.up * std::cos(kick) + (p.east * std::sin(az) + p.north * std::cos(az)) * std::sin(kick);
    const double w = omega(opt);

    double t = 0.0;
    Y y = pad_state(v, m, opt);
    Thrusting boost{&v.booster, v.booster_tw * v.liftoff_mass() / v.booster.isp_sl, {}};
    const double m_burnout = v.booster_empty() + v.ship_stack();
    // In the vertical rise and the pitch-over, using up the booster's ascent propellant first means
    // the phase's event was never reached.
    const std::vector<FailureEvent> early_meco{{[m_burnout](double, const Y& yy) { return yy[6] - m_burnout; },
                                                Termination::PhaseEventNotReached,
                                                "the booster's ascent propellant was used before the phase's event"}};

    boost.u = [&](double tt, const Y&, const Vec3&) { return rot_z(p.up, w * tt); };
    if (!run_phase(c, boost, Phase::Vertical, t, y,
                   [&](double, const Y& yy) { return m.pitchover_speed - norm(air_velocity(yy, opt)); }, 1000.0,
                   early_meco)) {
        return f;
    }
    f.t_vertical = t;

    boost.u = [&](double tt, const Y&, const Vec3&) { return rot_z(tilt, w * tt); };
    if (!run_phase(c, boost, Phase::PitchOver, t, y,
                   [&](double tt, const Y& yy) {
                       return dot(normalized(air_velocity(yy, opt)), rot_z(p.up, w * tt)) - std::cos(kick);
                   },
                   1000.0, early_meco)) {
        return f;
    }
    f.t_pitchover = t;

    boost.u = [](double, const Y&, const Vec3& vr) { return normalized(vr); };
    if (!run_phase(c, boost, Phase::GravityTurn, t, y, [&](double, const Y& yy) { return yy[6] - m_burnout; },
                   1000.0)) {
        return f;
    }
    f.t_burnout = t;  // MECO
    f.y_burnout = y;

    // Coast with the stages still together until separation (P18-08).
    const Thrusting coast{&v.ship, 0.0, {}};
    if (m.separation_delay > 0.0 && !run_phase(c, coast, Phase::Coast, t, y, nullptr, t + m.separation_delay)) {
        return f;
    }

    // Separation: the stages part with relative speed separation_dv along the vehicle axis (v_rel
    // at zero angle of attack), momentum conserved. The change of the spacecraft's |v| is booked
    // as ideal dv, so the loss identity stays exact.
    f.t_separation = t;
    f.y_pre_separation = y;
    const double ms = v.ship_stack();
    const double mb = v.booster_empty();
    const Vec3 axis = normalized(air_velocity(y, opt));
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
        return step(c, coast, Phase::Coast, t_sep, yb, tt).y;
    };
    const auto clearance = [&](double tt, const Y& yy) { return norm(pos(yy) - pos(booster_at(tt))); };
    const auto q_of = [&](double tt, const Y& yy) {
        return evaluate(tt, yy, v, coast, Phase::Coast, opt).s.dynamic_pressure;
    };

    // Coast to the planned ignition time.
    const double planned = std::max(t_sep, f.t_burnout + m.staging_coast);
    f.t_planned_ignition = planned;
    if (planned > t && !run_phase(c, coast, Phase::Coast, t, y, nullptr, planned)) return f;

    // Ignition only when its conditions hold (P18-08): never forced.
    const auto unmet = [&](double tt, const Y& yy) {
        return std::max((m.min_clearance - clearance(tt, yy)) / std::max(m.min_clearance, 1.0),
                        (q_of(tt, yy) - m.ignition_max_q) / m.ignition_max_q);
    };
    if (unmet(t, y) > 0.0) {
        const std::pair<Termination, std::function<std::string(double, const Y&)>> timeout{
            Termination::IgnitionConditionsNotMet, [&](double tt, const Y& yy) {
                char msg[256];
                std::snprintf(msg, sizeof msg,
                              "spacecraft ignition conditions not met within %.3g s of the planned time: clearance "
                              "%.3f m (needs >= %.3f m), dynamic pressure %.1f Pa (needs <= %.1f Pa)",
                              m.max_ignition_wait, clearance(tt, yy), m.min_clearance, q_of(tt, yy), m.ignition_max_q);
                return std::string(msg);
            }};
        if (!run_phase(c, coast, Phase::IgnitionWait, t, y, unmet, planned + m.max_ignition_wait, {}, &timeout)) {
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
        if (f.error.empty()) f.error = "booster flight failed";
        return f;
    }
    if (!keep_log) f.log.clear();
    Ctx c{v, opt, f, keep_log};
    double t = booster.t_ignition;
    Y y = booster.y_ignition;
    const double t_ign = t;
    // A burn cannot last longer than all the propellant at the lowest flow the throttle can reach
    // (the acceleration limit at the empty mass): longer requests come from a diverging Newton step.
    const double mdot_full = v.ship_tw * v.ship_stack() / v.ship.isp_vac;
    const double t_max = v.ship.propellant / std::min(mdot_full, v.max_accel_g * (v.payload + v.ship.dry) / v.ship.isp_vac);
    if (!(s.t_cut > 0.0 && s.t_cut <= t_max)) {
        return f.ok = terminate(c, Termination::InvalidInput, Phase::Spacecraft, t, y,
                                "cutoff time outside (0, " + std::to_string(t_max) + "] s"),
               f;
    }
    Thrusting ship{&v.ship, mdot_full, {}};
    ship.u = [&](double tt, const Y& yy, const Vec3&) {
        const Vec3 r = pos(yy);
        const Vec3 rh = normalized(r);
        const Vec3 nh = normalized(cross(r, vel(yy)));
        const Vec3 eh = cross(nh, rh);
        const double th = std::atan(s.a + s.b * (tt - t_ign));
        return (eh * std::cos(s.psi) + nh * std::sin(s.psi)) * std::cos(th) + rh * std::sin(th);
    };
    // Burn to the cutoff time; running dry or reaching the ground ends the flight.
    const double empty = v.payload + v.ship.dry;
    if (!run_phase(c, ship, Phase::Spacecraft, t, y, nullptr, t_ign + s.t_cut,
                   {{[empty](double, const Y& yy) { return yy[6] - empty; }, Termination::PropellantDepleted,
                     "ran out of propellant before cutoff"}})) {
        return f;
    }
    f.t_cutoff = t;
    f.y_cutoff = y;
    f.termination = Termination::Cutoff;
    f.termination_phase = Phase::Spacecraft;
    f.termination_time = t;
    f.termination_state = y;
    f.termination_height = height(y);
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

double err_norm(const std::array<double, 4>& e, double scale) {
    // Scaled so that each AV-1 tolerance counts as 1.
    double s = 0.0;
    for (std::size_t i = 0; i < 4; ++i) s = std::max(s, std::abs(e[i]) / (kInsertionTolerance[i] * scale));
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
        if (err_norm(e, opt.tolerance_scale) < 1.0) {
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
            if (ship_only(xn, en, fn) && (err_norm(en, opt.tolerance_scale) < err_norm(e, opt.tolerance_scale) || lam < 0.1)) {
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


GateReport evaluate_gates(const Vehicle& v, const Mission& m, const Solution& s, double sizing_losses,
                          const Options& opt) {
    GateReport rep;
    auto& g = rep.gates;
    g = {Gate{"AV-1", false, ""}, Gate{"AV-2", false, ""}, Gate{"AV-3", false, ""}};
    char buf[512];
    const Flight& f = s.flight;
    const bool flown = s.ok && f.ok && f.termination == Termination::Cutoff;

    // AV-1: orbital insertion (specification 2.1).
    bool inserted = flown;
    if (inserted) {
        for (std::size_t i = 0; i < 4; ++i) {
            inserted = inserted && std::abs(s.errors[i]) <= kInsertionTolerance[i] * opt.tolerance_scale;
        }
    }
    std::snprintf(buf, sizeof buf,
                  "radius error %.3g m (tol %.3g), flight-path angle %.3g deg (tol %.3g), speed error %.3g m/s (tol %.3g), "
                  "inclination error %.3g deg (tol %.3g)",
                  s.errors[0] * 1e3, kInsertionTolerance[0] * 1e3 * opt.tolerance_scale, s.errors[1],
                  kInsertionTolerance[1] * opt.tolerance_scale, s.errors[2], kInsertionTolerance[2] * opt.tolerance_scale,
                  s.errors[3], kInsertionTolerance[3] * opt.tolerance_scale);
    g[0].pass = inserted;
    g[0].detail = inserted ? buf
                           : (flown ? std::string("outside tolerance: ") + buf
                                    : "not reached: " + (f.error.empty() ? s.error : f.error));
    if (flown) {
        const auto el = state_to_elements(pos(f.y_cutoff), vel(f.y_cutoff), earth::kMu);
        rep.perigee_altitude = el.periapsis_m - earth::kRadius;
        rep.apogee_altitude = el.apoapsis_m - earth::kRadius;
    }

    // AV-2: the constraints (specification 2.2).
    auto& cs = rep.constraints;
    const auto add = [&](const char* id, const char* name, bool applicable, bool pass, double measured, double limit,
                         const std::string& detail) {
        cs.push_back(ConstraintCheck{id, name, applicable, applicable ? pass : true, measured, limit, detail});
    };
    add("C1", "thrust acceleration [g]", true, f.max_accel_g <= v.max_accel_g * (1.0 + 1e-9), f.max_accel_g,
        v.max_accel_g, "largest F/(m g0), refined between samples");
    add("C2", "dynamic pressure [Pa]", std::isfinite(v.q_limit), f.max_q <= v.q_limit, f.max_q, v.q_limit,
        std::isfinite(v.q_limit) ? "largest q, refined between samples" : "no limit set (S-06): recorded only");
    add("C3", "throttle range", true, f.min_throttle >= v.throttle_min - 1e-12, f.min_throttle, v.throttle_min,
        "smallest throttle used while thrusting; the upper bound holds by construction");
    {
        double resid = 0.0;
        double rel = 0.0;
        const bool sep = f.t_separation > 0.0;
        if (sep) {
            const double ms = v.ship_stack();
            const double mb = v.booster_empty();
            const Vec3 v0 = vel(f.y_pre_separation);
            resid = norm((vel(f.y_separation) - v0) * ms + (vel(f.y_booster_separation) - v0) * mb);
            rel = norm(vel(f.y_separation) - vel(f.y_booster_separation));
        }
        std::snprintf(buf, sizeof buf, "momentum residual %.3g kg m/s (<= 1e-6), relative speed %.12g m/s (%.12g)", resid,
                      rel, m.separation_dv);
        add("C4", "separation momentum [kg m/s]", true, sep && resid <= 1e-6 && std::abs(rel - m.separation_dv) <= 1e-9,
            resid, 1e-6, sep ? buf : "separation not reached");
    }
    {
        const bool lit = f.t_ignition > 0.0;
        const bool ok = lit && f.clearance_at_ignition >= m.min_clearance - 1e-9 &&
                        f.q_at_ignition <= m.ignition_max_q * (1.0 + 1e-9) &&
                        f.t_ignition - f.t_planned_ignition <= m.max_ignition_wait + 1e-9;
        std::snprintf(buf, sizeof buf, "clearance %.6g m (>= %.6g), q %.6g Pa (<= %.6g), wait %.6g s (<= %.6g)",
                      f.clearance_at_ignition, m.min_clearance, f.q_at_ignition, m.ignition_max_q,
                      f.t_ignition - f.t_planned_ignition, m.max_ignition_wait);
        add("C5", "ignition conditions (clearance [m])", true, ok, f.clearance_at_ignition, m.min_clearance,
            lit ? buf : "spacecraft did not ignite");
    }
    {
        const double d = f.y_burnout[6] - (v.booster_empty() + v.ship_stack());
        add("C6", "booster reserve kept [kg]", true, f.t_burnout > 0.0 && std::abs(d) <= 1e-4, d, 1e-4,
            "stack mass at MECO minus (booster dry + reserve + spacecraft stack)");
    }
    add("C7", "spacecraft margin [kg]", true, flown && s.margin >= 0.0, flown ? s.margin : 0.0, 0.0,
        flown ? "propellant at cutoff beyond the spacecraft's reserve" : "cutoff not reached");
    add("C8", "no ground contact", true, f.termination != Termination::GroundImpact,
        f.termination == Termination::GroundImpact ? f.termination_time : 0.0, 0.0,
        f.termination == Termination::GroundImpact ? f.error : "no contact in the ascent phases");
    std::string why;
    for (const auto& c : cs) {
        if (c.applicable && !c.pass) why += (why.empty() ? "" : "; ") + std::string(c.id) + " " + c.name;
    }
    g[1].pass = inserted && why.empty();
    std::snprintf(buf, sizeof buf, "margin %.1f kg; max thrust acceleration %.6f g; min throttle %.4f; max q %.1f Pa",
                  s.margin, f.max_accel_g, f.min_throttle, f.max_q);
    g[1].detail = std::string(buf) + (why.empty() ? "" : " | FAILS: " + why) + (inserted ? "" : " | AV-1 not passed");

    // AV-3: the loss identity and its signs (specification 2.3); the allowance is a finding.
    const Y y0 = pad_state(v, m, opt);
    const double v0 = std::hypot(y0[3], y0[4], y0[5]);
    const double v1 = std::hypot(f.y_cutoff[3], f.y_cutoff[4], f.y_cutoff[5]);
    const double total = f.gravity_loss() + f.drag_loss() + f.steering_loss();
    const double residual = std::abs(f.ideal_dv() - total - (v1 - v0));
    const bool closes = residual <= 1e-4 && f.gravity_loss() > 0.0 && f.drag_loss() >= 0.0 && f.steering_loss() >= 0.0;
    g[2].pass = inserted && closes;
    if (std::isnan(sizing_losses)) {
        rep.allowance = "NOT_GIVEN";
    } else {
        rep.allowance = total <= sizing_losses ? "WITHIN" : "EXCEEDS";
        rep.allowance_ratio = total / sizing_losses;
    }
    std::snprintf(buf, sizeof buf,
                  "identity residual %.2e m/s (<= 1e-4); losses gravity %.3f, drag %.3f, steering %.3f, total %.3f m/s; "
                  "sizing allowance %.1f m/s: %s (ratio %.4f)",
                  residual, f.gravity_loss(), f.drag_loss(), f.steering_loss(), total, sizing_losses,
                  rep.allowance.c_str(), rep.allowance_ratio);
    g[2].detail = std::string(buf) + (closes ? "" : " | FAILS: the loss accounting does not close or a sign is wrong") +
                  (inserted ? "" : " | AV-1 not passed");
    return rep;
}

std::string canonical_configuration(const Vehicle& v, const Mission& m, const Options& o) {
    std::vector<std::pair<std::string, std::string>> kv;
    const auto num = [](double x) {
        char b[40];
        std::snprintf(b, sizeof b, "%.17g", x);
        return std::string(b);
    };
    const auto flag = [](bool x) { return std::string(x ? "1" : "0"); };
    std::string cd;
    for (const auto& [mach, c] : v.cd_mach) cd += (cd.empty() ? "" : ",") + num(mach) + ":" + num(c);
    kv = {{"payload_kg", num(v.payload)},
          {"booster_dry_kg", num(v.booster.dry)},
          {"booster_propellant_kg", num(v.booster.propellant)},
          {"booster_reserve_kg", num(v.booster.reserve)},
          {"booster_isp_sl_s", num(v.booster.isp_sl)},
          {"booster_isp_vac_s", num(v.booster.isp_vac)},
          {"ship_dry_kg", num(v.ship.dry)},
          {"ship_propellant_kg", num(v.ship.propellant)},
          {"ship_reserve_kg", num(v.ship.reserve)},
          {"ship_isp_sl_s", num(v.ship.isp_sl)},
          {"ship_isp_vac_s", num(v.ship.isp_vac)},
          {"booster_tw", num(v.booster_tw)},
          {"ship_tw", num(v.ship_tw)},
          {"max_accel_g", num(v.max_accel_g)},
          {"throttle_min", num(v.throttle_min)},
          {"throttle_max", num(v.throttle_max)},
          {"q_limit_pa", num(v.q_limit)},
          {"ground_ref_offset_m", num(v.ground_ref_offset)},
          {"diameter_m", num(v.diameter)},
          {"cd_mach", cd},
          {"latitude_deg", num(m.latitude_deg)},
          {"target_radius_m", num(m.target_radius)},
          {"inclination_deg", num(m.inclination_deg)},
          {"pitchover_speed_mps", num(m.pitchover_speed)},
          {"separation_delay_s", num(m.separation_delay)},
          {"separation_dv_mps", num(m.separation_dv)},
          {"staging_coast_s", num(m.staging_coast)},
          {"min_clearance_m", num(m.min_clearance)},
          {"ignition_max_q_pa", num(m.ignition_max_q)},
          {"max_ignition_wait_s", num(m.max_ignition_wait)},
          {"rtol", num(o.rtol)},
          {"atol", num(o.atol)},
          {"sample_s", num(o.sample)},
          {"max_steps_per_second", num(o.max_steps_per_second)},
          {"tolerance_scale", num(o.tolerance_scale)},
          {"kick_min_deg", num(o.kick_min)},
          {"kick_max_deg", num(o.kick_max)},
          {"kick_step_deg", num(o.kick_step)},
          {"kick_tol_deg", num(o.kick_tol)},
          {"model_gravity", flag(o.gravity)},
          {"model_j2", flag(o.j2)},
          {"model_atmosphere", flag(o.atmosphere)},
          {"model_earth_rotation", flag(o.earth_rotation)}};
    std::sort(kv.begin(), kv.end());
    std::string out;
    for (const auto& [k, x] : kv) out += k + "=" + x + "\n";
    return out;
}

std::string configuration_sha256(const Vehicle& v, const Mission& m, const Options& opt) {
    return core::sha256_hex(canonical_configuration(v, m, opt));
}

}  // namespace vtvl::orbit::ascent
