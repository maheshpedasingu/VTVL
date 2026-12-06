// descent.cpp - see descent.hpp (DC-6c).
#include "orbit/descent.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "orbit/ascent.hpp"
#include "orbit/constants.hpp"
#include "orbit/dop853.hpp"
#include "orbit/frames.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::orbit::descent {

using core::Vec3;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kUssaR0 = 6356766.0;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEventTolerance = 1e-9;   // s, bisection width (as the recovery)

Vec3 pos(const Y& y) { return {y[0], y[1], y[2]}; }
Vec3 vel(const Y& y) { return {y[3], y[4], y[5]}; }
Vec3 rot_z(const Vec3& a, double th) {
    const double c = std::cos(th);
    const double s = std::sin(th);
    return {c * a.x - s * a.y, s * a.x + c * a.y, a.z};
}
Vec3 omega_cross(const Vec3& r) { return cross(Vec3{0.0, 0.0, earth::kRotationRate}, r); }
double height(const Y& y) { return ecef_to_geodetic(pos(y)).h; }   // latitude and height do not depend on rotation

Vec3 gravity(const Vec3& r) {   // point mass + J2 (as recovery.cpp)
    const double rr = norm(r);
    const double c = 1.5 * earth::kJ2 * (earth::kRadius / rr) * (earth::kRadius / rr);
    const double s = 5.0 * (r.z / rr) * (r.z / rr);
    const double f = -earth::kMu / (rr * rr * rr);
    return {f * r.x * (1.0 + c * (1.0 - s)), f * r.y * (1.0 + c * (1.0 - s)), f * r.z * (1.0 + c * (3.0 - s))};
}

Vec3 turn(const Vec3& u, const Vec3& want, double max_angle) {   // as recovery.cpp
    const double c = std::clamp(dot(u, want), -1.0, 1.0);
    const double ang = std::acos(c);
    if (ang <= max_angle || ang < 1e-12) return want;
    Vec3 axis = cross(u, want);
    if (norm(axis) < 1e-12) axis = cross(u, std::abs(u.x) < 0.9 ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0});
    axis = normalized(axis);
    const double s = std::sin(max_angle);
    const double k = std::cos(max_angle);
    return normalized(u * k + cross(axis, u) * s + axis * (dot(axis, u) * (1.0 - k)));
}
double angle(const Vec3& a, const Vec3& b) { return std::acos(std::clamp(dot(a, b), -1.0, 1.0)); }

struct Cmd {
    bool belly{true};
    Vec3 b{1.0, 0.0, 0.0};
    bool engines{false};
    double accel{0.0};
};

struct Ctx {
    const Vehicle& v;
    const Site& s;
    const Tolerance& tol;
    const Plan& p;
    const Options& o;
    double theta0;
    Vec3 tower, te, tn, tu, gate;
    long steps{0};
};

double theta(const Ctx& c, double t) { return c.theta0 + earth::kRotationRate * t; }
Vec3 ecef_of(const Ctx& c, const Y& y, double t) { return rot_z(pos(y), -theta(c, t)); }
Vec3 ground_vel_ecef(const Ctx& c, const Y& y, double t) { return rot_z(vel(y) - omega_cross(pos(y)), -theta(c, t)); }
Vec3 eci_dir(const Ctx& c, const Vec3& d, double t) { return rot_z(d, theta(c, t)); }
Vec3 v_rel(const Y& y) { return vel(y) - omega_cross(pos(y)); }

Y rhs(const Vehicle& v, const Cmd& cmd, const Y& y) {
    const Vec3 r = pos(y);
    const double m = y[6];
    const auto at = world::ussa1976_state(std::max(0.0, height(y)), kUssaR0);
    const double isp = ascent::isp_at_pressure(v.isp_sl, v.isp_vac, at.pressure_pa);
    double f = 0.0;
    if (cmd.engines) {
        const double f_av = v.max_thrust * isp / v.isp_sl;
        f = std::clamp(cmd.accel * m / f_av, v.throttle_min, v.throttle_max) * f_av;
    }
    Vec3 acc = gravity(r) + cmd.b * (f / m);
    const Vec3 vr = v_rel(y);
    const double s = norm(vr);
    if (at.density_kg_m3 > 0.0 && s > 0.0) {
        double area;
        if (cmd.belly) {
            area = v.area(1.0, 0.0);
        } else {
            const double ca = std::abs(dot(cmd.b, vr)) / s;
            area = v.area(std::sqrt(std::max(0.0, 1.0 - ca * ca)), ca);
        }
        acc = acc + vr * (-0.5 * at.density_kg_m3 * s * v.cd * area / m);
    }
    return {y[3], y[4], y[5], acc.x, acc.y, acc.z, f > 0.0 ? -f / (kG0 * isp) : 0.0, f / m};
}

Y integrate(Ctx& c, const Cmd& cmd, double t0, const Y& y0, double t1) {
    IntegrationOptions io;
    io.rtol = c.o.rtol;
    io.atol = c.o.atol;
    io.max_steps = std::max(3L, static_cast<long>(std::ceil(c.o.max_steps_per_second * std::abs(t1 - t0))));
    auto r = integrate_dop853<8>([&](double, const Y& y) { return rhs(c.v, cmd, y); }, t0, y0, t1, io);
    c.steps += r.steps;
    if (!r.ok) throw std::runtime_error("descent: integration failed (" + r.error + ")");
    return r.y;
}

struct Advance {
    double t{0.0};
    Y y{};
    int event{-1};   // index of the event that stopped the segment (-1: none)
};

// One fixed-command segment; stops at the earliest event g_k(y) <= 0 (each positive at the start), located by
// bisection on re-integration.
Advance advance(Ctx& c, const Cmd& cmd, double t0, const Y& y0, double t1, const std::vector<std::function<double(const Y&)>>& ev) {
    const Y y1 = integrate(c, cmd, t0, y0, t1);
    Advance best{t1, y1, -1};
    for (std::size_t k = 0; k < ev.size(); ++k) {
        if (ev[k](y1) > 0.0) continue;
        double a = t0, b = t1;
        Y yb = y1;
        for (int i = 0; i < 80 && b - a > kEventTolerance; ++i) {
            const double m = 0.5 * (a + b);
            const Y ym = integrate(c, cmd, t0, y0, m);
            if (ev[k](ym) <= 0.0) {
                b = m;
                yb = ym;
            } else {
                a = m;
            }
        }
        if (best.event < 0 || b < best.t) best = {b, yb, static_cast<int>(k)};
    }
    return best;
}

Point point(const Ctx& c, double t, const Y& y) {
    const Vec3 d = ecef_of(c, y, t) - c.tower;
    const Vec3 w = ground_vel_ecef(c, y, t);
    return {t, {dot(d, c.te), dot(d, c.tn), dot(d, c.tu)}, {dot(w, c.te), dot(w, c.tn), dot(w, c.tu)}, height(y)};
}

std::vector<GateCheck> gate_checks(const Ctx& c, const Tolerance& tol, double t, const Y& y, const Vec3& b) {   // as recovery.cpp
    const Vec3 d = ecef_of(c, y, t) - c.gate;
    const Vec3 w = ground_vel_ecef(c, y, t);
    const auto mk = [](const char* n, double value, double limit) {
        return GateCheck{n, value, limit, limit - std::abs(value), std::abs(value) <= limit};
    };
    std::vector<GateCheck> g{mk("horizontal position error [m]", std::hypot(dot(d, c.te), dot(d, c.tn)), tol.horizontal_position),
                             mk("vertical position error [m]", dot(d, c.tu), tol.vertical_position),
                             mk("horizontal speed [m/s]", std::hypot(dot(w, c.te), dot(w, c.tn)), tol.horizontal_speed),
                             mk("vertical speed [m/s]", dot(w, c.tu), tol.vertical_speed)};
    if (tol.max_tilt_deg < 180.0) {
        const Vec3 be = rot_z(b, -theta(c, t));
        const Vec3 up = normalized(ecef_of(c, y, t));   // geocentric up: within 0.2 deg of the geodetic one here
        g.push_back(mk("tilt [deg]", angle(be, up) / kDeg, tol.max_tilt_deg));
    }
    return g;
}

struct BurnRun {
    bool feasible{false};
    bool gate_evaluated{false};
    std::string why;
    double t_end{0.0};
    Y y_end{};
    std::vector<GateCheck> gate;
    double max_turn{0.0};
    Vec3 b_end;
    std::vector<Segment> segs;
};

// ZEM/ZEV to c.gate at t0 + tgo (recovery.cpp fly_landing's law, in the tower frame). With tilt_cap > 0 (the settle
// segment), the commanded acceleration's horizontal part is limited to tan(tilt_cap) times its vertical part, so the
// thrust stays within tilt_cap of the tower's vertical; checked at the end against `tol`.
BurnRun fly_burn(Ctx& c, double t0, const Y& y0, Vec3 b, double tgo_total, bool keep, const Tolerance& tol, double tilt_cap = 0.0,
                 Phase phase = Phase::Burn, double tgo_floor = 0.0, bool upright_first = false, bool terminal_vertical = false) {
    BurnRun br;
    const double dry = c.v.dry;
    const std::vector<std::function<double(const Y&)>> ev{[dry](const Y& y) { return y[6] - dry; },
                                                          [](const Y& y) { return height(y); }};
    const double t_end = t0 + tgo_total;
    double t = t0;
    Y y = y0;
    const double max_turn = c.v.turn_rate_deg * kDeg * c.p.dt;
    while (t < t_end - 1e-12) {
        const double tn = std::min(t + c.p.dt, t_end);
        const double tgo = t_end - t;
        const Vec3 d = ecef_of(c, y, t) - c.gate;
        const Vec3 w = ground_vel_ecef(c, y, t);
        const Vec3 p{dot(d, c.te), dot(d, c.tn), dot(d, c.tu)};
        const Vec3 vv{dot(w, c.te), dot(w, c.tn), dot(w, c.tu)};
        const Vec3 r_ecef = ecef_of(c, y, t);
        const Vec3 g_eff = gravity(r_ecef) - cross(Vec3{0.0, 0.0, earth::kRotationRate}, omega_cross(r_ecef));
        const Vec3 gt{dot(g_eff, c.te), dot(g_eff, c.tn), dot(g_eff, c.tu)};
        Vec3 acmd;
        if (tgo > 1e-6) {
            // tgo_floor (> 0, the settle-miss study): the law uses at least this time to go, so its gains (6/tgo^2, 2/tgo) do
            // not grow without bound in the last steps
            const double tl = std::max(tgo, tgo_floor);
            if (terminal_vertical) {
                // the terminal-acceleration form: the total acceleration quadratic in time, reaching the gate at rest with
                // zero total acceleration (thrust = -gravity: vertical); 12 ZEM/tgo^2 - 6 ZEV/tgo on the kinematic terms
                const Vec3 zem_k = (p + vv * tl) * -1.0;
                const Vec3 zev_k = (phase == Phase::Settle ? Vec3{0.0, 0.0, 0.0} : c.s.gate_velocity) - vv;
                acmd = zem_k * (12.0 / (tl * tl)) - zev_k * (6.0 / tl) - gt;
            } else {
                const Vec3 zem = (p + vv * tl + gt * (0.5 * tl * tl)) * -1.0;
                const Vec3 zev = (phase == Phase::Settle ? Vec3{0.0, 0.0, 0.0} : c.s.gate_velocity) - (vv + gt * tl);   // the settle ends at rest
                acmd = zem * (6.0 / (tl * tl)) - zev * (2.0 / tl);
            }
        }
        if (tilt_cap > 0.0) {
            const double up = std::max(acmd.z, 1e-6), across = std::hypot(acmd.x, acmd.y);
            const double lim = up * std::tan(tilt_cap);
            const double f = across > lim ? lim / across : 1.0;
            acmd = {acmd.x * f, acmd.y * f, up};
        }
        Cmd cmd;
        cmd.belly = false;
        cmd.engines = true;
        const Vec3 up_eci = eci_dir(c, c.tu, t);
        if (upright_first && angle(b, up_eci) > tilt_cap + 1e-9) {
            // the settle's first part (upright_first): while the vehicle points more than tilt_cap from the vertical,
            // it only turns upright, the engines at minimum throttle (accel 0 clamps to throttle_min)
            const Vec3 nb = turn(b, up_eci, max_turn);
            br.max_turn = std::max(br.max_turn, angle(b, nb));
            b = nb;
            cmd.accel = 0.0;
        } else if (norm(acmd) > 1e-9) {
            const Vec3 want = eci_dir(c, normalized(c.te * acmd.x + c.tn * acmd.y + c.tu * acmd.z), t);
            const Vec3 nb = turn(b, want, max_turn);
            br.max_turn = std::max(br.max_turn, angle(b, nb));
            b = nb;
            cmd.accel = norm(acmd);
        }
        cmd.b = b;
        const Advance a = advance(c, cmd, t, y, tn, ev);
        if (keep && a.t > t) br.segs.push_back({t, a.t, phase, false, b, true, cmd.accel});
        t = a.t;
        y = a.y;
        if (a.event == 0) {
            br.why = "propellant ran out during the landing burn";
            break;
        }
        if (a.event == 1) {
            br.why = "reached the ground before the gate time";
            break;
        }
    }
    br.t_end = t;
    br.y_end = y;
    br.b_end = b;
    if (!br.why.empty()) return br;
    br.gate_evaluated = true;
    br.gate = gate_checks(c, tol, t, y, b);
    br.feasible = std::all_of(br.gate.begin(), br.gate.end(), [](const GateCheck& g) { return g.pass; });
    for (const auto& g : br.gate) {
        if (!g.pass) br.why += (br.why.empty() ? "" : "; ") + g.name + " = " + std::to_string(g.value);
    }
    return br;
}

}  // namespace

double Vehicle::area(double sin_alpha, double cos_alpha) const {
    return length * diameter * std::abs(sin_alpha) + std::numbers::pi * diameter * diameter / 4.0 * std::abs(cos_alpha);
}

void Vehicle::validate() const {
    if (!(dry > 0.0 && isp_sl > 0.0 && isp_vac >= isp_sl && max_thrust > 0.0 && throttle_min > 0.0 &&
          throttle_min <= throttle_max && throttle_max <= 1.0 && length > 0.0 && diameter > 0.0 && cd > 0.0 &&
          turn_rate_deg > 0.0)) {
        throw std::invalid_argument("descent: invalid vehicle");
    }
}

void Site::validate() const {
    if (!(std::abs(lat_deg) <= 90.0 && std::isfinite(lon_deg) && gate_height > 0.0 && std::isfinite(gate_east) && std::isfinite(gate_north) &&
          std::isfinite(gate_velocity.x) && std::isfinite(gate_velocity.y) && std::isfinite(gate_velocity.z))) {
        throw std::invalid_argument("descent: invalid site");
    }
}

void Plan::validate() const {
    if (!(flip_height > 0.0 && flip_tolerance_deg > 0.0 && dt > 0.0 && fall_step > 0.0 && tgo_min > 0.0 && tgo_max >= tgo_min &&
          tgo_step > 0.0 && settle.height >= 0.0 && settle.max_tilt_deg > 0.0 && settle.max_tilt_deg < 90.0 && settle.tgo_min > 0.0 &&
          settle.tgo_max >= settle.tgo_min && settle.tgo_step > 0.0 && settle.tol_horizontal_position > 0.0 &&
          settle.tol_vertical_position > 0.0 && settle.tol_horizontal_speed > 0.0 && settle.tol_vertical_speed > 0.0 &&
          settle.tol_tilt_deg > 0.0 && settle.tgo_floor_s >= 0.0 && burn_tgo_floor_s >= 0.0)) {
        throw std::invalid_argument("descent: invalid plan");
    }
}

const char* to_string(Phase p) {
    switch (p) {
        case Phase::Fall: return "fall";
        case Phase::Flip: return "flip";
        case Phase::Burn: return "burn";
        case Phase::Settle: return "settle";
    }
    return "?";
}

const char* to_string(Outcome o) {
    switch (o) {
        case Outcome::None: return "none";
        case Outcome::GateReached: return "gate_reached";
        case Outcome::GateMissed: return "gate_missed";
        case Outcome::PropellantDepleted: return "propellant_depleted";
        case Outcome::GroundImpact: return "ground_impact";
    }
    return "?";
}

Result fly(const Vehicle& v, const Site& s, const Tolerance& tol, const Plan& p, const Options& o, double theta0, const Y& y0,
           bool fall_only, bool keep_segments) {
    v.validate();
    s.validate();
    p.validate();
    if (!(y0[6] > 0.0)) throw std::invalid_argument("descent: invalid mass");
    Ctx c{v, s, tol, p, o, theta0, {}, {}, {}, {}, {}};
    const Geodetic base{s.lat_deg * kDeg, s.lon_deg * kDeg, 0.0};
    c.tower = geodetic_to_ecef(base);
    c.te = {-std::sin(base.lon), std::cos(base.lon), 0.0};
    c.tu = {std::cos(base.lat) * std::cos(base.lon), std::cos(base.lat) * std::sin(base.lon), std::sin(base.lat)};
    c.tn = cross(c.tu, c.te);
    c.gate = geodetic_to_ecef({base.lat, base.lon, s.gate_height}) + c.te * s.gate_east + c.tn * s.gate_north;

    Result r;
    r.start = point(c, 0.0, y0);
    r.mass_start = y0[6];
    if (height(y0) <= p.flip_height) throw std::invalid_argument("descent: the hand-over is below the flip height");

    // Fall: belly-first to the flip height.
    const std::vector<std::function<double(const Y&)>> fall_ev{[&p](const Y& y) { return height(y) - p.flip_height; }};
    double t = 0.0;
    Y y = y0;
    Cmd belly;
    for (int i = 0;; ++i) {
        if (i > 100000) throw std::runtime_error("descent: the fall did not end");
        const Advance a = advance(c, belly, t, y, t + p.fall_step, fall_ev);
        if (keep_segments && a.t > t) r.segments.push_back({t, a.t, Phase::Fall, true, {1.0, 0.0, 0.0}, false, 0.0});
        t = a.t;
        y = a.y;
        if (a.event == 0) break;
    }
    r.fall_time = t;
    r.flip_start = point(c, t, y);
    if (fall_only) {
        r.y_end = y;
        r.end = r.flip_start;
        r.mass_end = y[6];
        r.propellant_left = y[6] - v.dry;
        r.steps = c.steps;
        return r;
    }

    // Flip: from belly-first (nose along the hand-over's ground track) to engines down, engines at minimum throttle.
    const Vec3 w0 = ground_vel_ecef(c, y0, 0.0);
    const Vec3 up0 = normalized(ecef_of(c, y0, 0.0));
    Vec3 h = w0 - up0 * dot(w0, up0);
    h = norm(h) > 1e-9 ? normalized(h) : c.te;
    const Vec3 vh = normalized(v_rel(y));
    Vec3 b = eci_dir(c, h, t);
    b = b - vh * dot(b, vh);
    b = norm(b) > 1e-9 ? normalized(b) : normalized(cross(vh, Vec3{0.0, 0.0, 1.0}));
    const double max_turn = v.turn_rate_deg * kDeg * p.dt;
    const double dry = v.dry;
    const std::vector<std::function<double(const Y&)>> burn_ev{[dry](const Y& yy) { return yy[6] - dry; },
                                                               [](const Y& yy) { return height(yy); }};
    const double t_flip = t;
    const double m_flip = y[6];
    for (int i = 0;; ++i) {
        if (i > 10000) throw std::runtime_error("descent: the flip did not end");
        const Vec3 target = normalized(v_rel(y)) * -1.0;
        if (angle(b, target) <= p.flip_tolerance_deg * kDeg) break;
        const Vec3 nb = turn(b, target, max_turn);
        r.max_turn_deg_per_step = std::max(r.max_turn_deg_per_step, angle(b, nb) / kDeg);
        b = nb;
        Cmd cmd{false, b, true, 0.0};
        const Advance a = advance(c, cmd, t, y, t + p.dt, burn_ev);
        if (keep_segments && a.t > t) r.segments.push_back({t, a.t, Phase::Flip, false, b, true, 0.0});
        t = a.t;
        y = a.y;
        if (a.event >= 0) {
            r.outcome = a.event == 0 ? Outcome::PropellantDepleted : Outcome::GroundImpact;
            r.reason = a.event == 0 ? "propellant ran out during the flip" : "reached the ground during the flip";
            break;
        }
    }
    r.flip_time = t - t_flip;
    r.flip_propellant = m_flip - y[6];
    r.flip_end = point(c, t, y);
    const Vec3 gate_final = c.gate;
    if (p.settle.on()) c.gate = gate_final + c.tu * p.settle.height;   // the burn aims above the gate
    if (r.outcome == Outcome::None) {
        // Burn: the time to go by prediction search.
        double best_m = -kInf, best_tgo = 0.0, closest_score = -kInf, closest_tgo = p.tgo_min, latest_end = -kInf,
               latest_tgo = p.tgo_min;
        bool any_gate = false;
        const int n = static_cast<int>(std::floor((p.tgo_max - p.tgo_min) / p.tgo_step + 1e-9)) + 1;
        for (int k = 0; k < n; ++k) {
            const double tgo = p.tgo_min + k * p.tgo_step;
            const BurnRun br = fly_burn(c, t, y, b, tgo, false, c.tol, 0.0, Phase::Burn, p.burn_tgo_floor_s, false,
                                        p.burn_terminal_vertical);
            if (br.feasible) {
                ++r.tgo_feasible;
                if (br.y_end[6] > best_m) {
                    best_m = br.y_end[6];
                    best_tgo = tgo;
                }
            } else if (br.gate_evaluated) {
                double score = 0.0;
                for (const auto& g : br.gate) score += std::min(0.0, g.margin);
                if (!any_gate || score > closest_score) {
                    closest_score = score;
                    closest_tgo = tgo;
                }
                any_gate = true;
            } else if (br.t_end > latest_end) {
                latest_end = br.t_end;
                latest_tgo = tgo;
            }
        }
        const double tgo = r.tgo_feasible > 0 ? best_tgo : (any_gate ? closest_tgo : latest_tgo);
        const double m_burn = y[6], dv0 = y[7];
        BurnRun br = fly_burn(c, t, y, b, tgo, keep_segments, c.tol, 0.0, Phase::Burn, p.burn_tgo_floor_s, false,
                              p.burn_terminal_vertical);
        r.burn_tgo = tgo;
        r.max_turn_deg_per_step = std::max(r.max_turn_deg_per_step, br.max_turn / kDeg);
        r.burn_propellant = m_burn - br.y_end[6];
        r.burn_ideal_dv = br.y_end[7] - dv0;
        r.gate = br.gate;
        if (keep_segments) r.segments.insert(r.segments.end(), br.segs.begin(), br.segs.end());
        t = br.t_end;
        y = br.y_end;
        b = br.b_end;
        if (br.feasible) {
            r.outcome = Outcome::GateReached;
        } else if (!br.gate_evaluated) {
            r.outcome = br.why.find("propellant") != std::string::npos ? Outcome::PropellantDepleted : Outcome::GroundImpact;
            r.reason = br.why;
        } else {
            r.outcome = Outcome::GateMissed;
            r.reason = br.why;
        }
        if (r.tgo_feasible == 0) r.reason = "no feasible time to go; the closest: " + r.reason;
        if (p.settle.on() && r.outcome == Outcome::GateReached) {
            // Settle: to the gate itself at rest, the thrust within max_tilt_deg of vertical; time to go by search.
            r.burn_end = point(c, t, y);
            c.gate = gate_final;
            Tolerance stol;
            stol.horizontal_position = p.settle.tol_horizontal_position;
            stol.vertical_position = p.settle.tol_vertical_position;
            stol.horizontal_speed = p.settle.tol_horizontal_speed;
            stol.vertical_speed = p.settle.tol_vertical_speed;
            stol.max_tilt_deg = p.settle.tol_tilt_deg;
            const double cap = p.settle.max_tilt_deg * kDeg;
            double sbest_m = -kInf, sbest = 0.0, sclose_score = -kInf, sclose = p.settle.tgo_min, slate_end = -kInf,
                   slate = p.settle.tgo_min;
            bool sany = false;
            const int ns = static_cast<int>(std::floor((p.settle.tgo_max - p.settle.tgo_min) / p.settle.tgo_step + 1e-9)) + 1;
            for (int k = 0; k < ns; ++k) {
                const double sg = p.settle.tgo_min + k * p.settle.tgo_step;
                const BurnRun sr = fly_burn(c, t, y, b, sg, false, stol, cap, Phase::Settle, p.settle.tgo_floor_s, p.settle.upright_first,
                                             p.settle.terminal_vertical);
                if (sr.feasible) {
                    ++r.settle_feasible;
                    if (sr.y_end[6] > sbest_m) {
                        sbest_m = sr.y_end[6];
                        sbest = sg;
                    }
                } else if (sr.gate_evaluated) {
                    double score = 0.0;
                    for (const auto& g : sr.gate) score += std::min(0.0, g.margin);
                    if (!sany || score > sclose_score) {
                        sclose_score = score;
                        sclose = sg;
                    }
                    sany = true;
                } else if (sr.t_end > slate_end) {
                    slate_end = sr.t_end;
                    slate = sg;
                }
            }
            const double sg = r.settle_feasible > 0 ? sbest : (sany ? sclose : slate);
            const double m_settle = y[6];
            BurnRun sr = fly_burn(c, t, y, b, sg, keep_segments, stol, cap, Phase::Settle, p.settle.tgo_floor_s, p.settle.upright_first,
                                             p.settle.terminal_vertical);
            r.settle_tgo = sg;
            r.max_turn_deg_per_step = std::max(r.max_turn_deg_per_step, sr.max_turn / kDeg);
            r.settle_propellant = m_settle - sr.y_end[6];
            if (keep_segments) r.segments.insert(r.segments.end(), sr.segs.begin(), sr.segs.end());
            t = sr.t_end;
            y = sr.y_end;
            b = sr.b_end;
            r.gate = sr.gate;
            if (sr.feasible) {
                r.reason.clear();
            } else if (!sr.gate_evaluated) {
                r.outcome = sr.why.find("propellant") != std::string::npos ? Outcome::PropellantDepleted : Outcome::GroundImpact;
                r.reason = "settle: " + sr.why;
            } else {
                r.outcome = Outcome::GateMissed;
                r.reason = std::string(r.settle_feasible == 0 ? "settle: no feasible time to go; the closest: " : "settle: ") + sr.why;
            }
        }
    }
    c.gate = gate_final;
    r.end = point(c, t, y);
    r.y_end = y;
    {
        const Vec3 be = rot_z(b, -theta(c, t));
        r.axis_end = {dot(be, c.te), dot(be, c.tn), dot(be, c.tu)};
    }
    r.mass_end = y[6];
    r.propellant_left = y[6] - v.dry;
    r.steps = c.steps;
    return r;
}

}  // namespace vtvl::orbit::descent
