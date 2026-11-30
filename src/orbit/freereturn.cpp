// freereturn.cpp - see freereturn.hpp.
#include "orbit/freereturn.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "orbit/frames.hpp"
#include "orbit/time.hpp"
#include "orbit/transfer.hpp"

namespace vtvl::orbit::freereturn {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kSample = 1800.0;  // coarse sampling of the trajectory [s]

GravityModel g2(const Spec& s) {  // G2, or G3 when the spec carries both ephemerides
    GravityModel g;
    g.kind = s.moon_ephemeris != nullptr && s.sun_ephemeris != nullptr ? Gravity::EarthMoonSun : Gravity::EarthMoon;
    g.epoch_tdb_s = s.tli_tdb_s;
    g.moon_ephemeris = s.moon_ephemeris;
    g.sun_ephemeris = s.sun_ephemeris;
    return g;
}

// A trial trajectory that passes through (or very near) the Moon's centre makes the integrator
// crawl; a normal 3-day arc needs a few hundred steps, so 20 000 marks a hopeless trial, which
// then counts as a failed evaluation and Newton halves its step.
State fly(const State& s, double t0, double t1, const GravityModel& g) {
    if (t1 == t0) {
        return s;
    }
    IntegrationOptions opt;
    opt.max_steps = 20'000;
    const auto r = propagate(s, t0, t1, g, opt);
    if (!r.ok) {
        throw std::runtime_error("freereturn: propagation failed: " + r.error);
    }
    return r.state;
}

double moon_range_rate(const State& s, double t, const GravityModel& g) {  // (r - rM).(v - vM)
    const State m = moon_state(g, t);
    return core::dot(s.r - m.r, s.v - m.v);
}

double altitude(const core::Vec3& r) { return ecef_to_geodetic(r).h; }  // rotation about z keeps h

core::Vec3 rotate_about(const core::Vec3& v, const core::Vec3& axis, double angle) {  // Rodrigues
    const double c = std::cos(angle), s = std::sin(angle);
    return c * v + s * core::cross(axis, v) + (1.0 - c) * core::dot(axis, v) * axis;
}

// Root of f in [a, b] with f(a) = fa, f(b) = fb of opposite signs: Illinois (modified regula
// falsi), to 1e-6 s.
template <class F>
double root(double a, double b, double fa, double fb, F&& f) {
    int side = 0;
    for (int it = 0; it < 100; ++it) {
        const double c = (a * fb - b * fa) / (fb - fa);
        if (b - a < 1e-6) {
            return c;
        }
        const double fc = f(c);
        if ((fc > 0.0) == (fb > 0.0)) {
            b = c;
            fb = fc;
            if (side == -1) fa *= 0.5;
            side = -1;
        } else {
            a = c;
            fa = fc;
            if (side == 1) fb *= 0.5;
            side = 1;
        }
        if (fc == 0.0 || std::abs(b - a) < 1e-6) {
            return c;
        }
    }
    return 0.5 * (a + b);
}

}  // namespace

Analysis analyse(const State& s0, const Spec& spec) {
    const GravityModel g = g2(spec);
    Analysis out;
    try {
        const double t_end = spec.max_days * 86400.0;
        State s = s0;
        double t = 0.0;
        double rr_prev = moon_range_rate(s, t, g);
        bool past_perilune = false;
        out.min_earth_altitude_after_perilune = std::numeric_limits<double>::infinity();
        while (t < t_end) {
            const double t_next = std::min(t + kSample, t_end);
            const State s_next = fly(s, t, t_next, g);
            if (!past_perilune) {
                const double rr = moon_range_rate(s_next, t_next, g);
                if (rr_prev < 0.0 && rr >= 0.0) {
                    const double tp = root(t, t_next, rr_prev, rr,
                                           [&](double m) { return moon_range_rate(fly(s, t, m, g), m, g); });
                    const State sp = fly(s, t, tp, g);
                    const State mp = moon_state(g, tp);
                    const core::Vec3 d = sp.r - mp.r, w = sp.v - mp.v;
                    const core::Vec3 hn = core::normalized(core::cross(mp.r, mp.v));
                    out.perilune.found = true;
                    out.perilune.t = tp;
                    out.perilune.altitude = core::norm(d) - kMoonRadius;
                    out.perilune.out_of_plane = core::dot(d, hn);
                    out.perilune.speed = core::norm(w);
                    out.perilune.energy = 0.5 * core::dot(w, w) - moon_gm(g) / core::norm(d);
                    past_perilune = true;
                }
                rr_prev = rr;
            } else {
                // The vacuum perigee of the return (the trajectory is flown on through the atmosphere,
                // which is not modelled here) is the zero of r.v from - to +. It can fall inside a
                // sample interval with both ends above the entry interface, so the entry crossing
                // is searched between the interval's start and the perigee when there is one.
                const double q0 = core::dot(s.r, s.v), q1 = core::dot(s_next.r, s_next.v);
                const bool perigee_here = q0 < 0.0 && q1 >= 0.0 && core::norm(s_next.r) < 100'000e3;
                double t_low = t_next;
                State s_low = s_next;
                if (perigee_here) {
                    const double tq = root(t, t_next, q0, q1, [&](double m) {
                        const State x = fly(s, t, m, g);
                        return core::dot(x.r, x.v);
                    });
                    s_low = fly(s, t, tq, g);
                    t_low = tq;
                    out.return_perigee_radius = core::norm(s_low.r);
                }
                // Entry interface: first downward crossing of the entry altitude.
                const double h0 = altitude(s.r) - spec.entry_altitude;
                const double h1 = altitude(s_low.r) - spec.entry_altitude;
                out.min_earth_altitude_after_perilune =
                    std::min(out.min_earth_altitude_after_perilune, h1 + spec.entry_altitude);
                if (!out.entry.reached && h0 > 0.0 && h1 <= 0.0) {
                    const double te = root(t, t_low, h0, h1, [&](double m) {
                        return altitude(fly(s, t, m, g).r) - spec.entry_altitude;
                    });
                    const State se = fly(s, t, te, g);
                    out.entry.reached = true;
                    out.entry.t = te;
                    out.entry.state = se;
                    out.entry.speed = core::norm(se.v);
                    out.entry.fpa_deg = std::asin(core::dot(se.r, se.v) / (core::norm(se.r) * out.entry.speed)) / kDeg;
                }
                if (perigee_here) {
                    break;
                }
                if (core::norm(s_next.r) < 0.5 * earth::kRadius) {  // through the Earth's centre region
                    break;
                }
            }
            s = s_next;
            t = t_next;
        }
        out.ok = out.perilune.found;
        if (!out.ok) {
            out.error = "no perilune within the time limit";
        }
    } catch (const std::exception& e) {
        out.ok = false;
        out.error = e.what();
    }
    return out;
}

namespace {

// Newton on the 3 dv components; `residual` returns false if the trajectory cannot be evaluated.
template <class R>
int newton(core::Vec3& dv, R&& residual, double tol, int max_iter, double fd_step) {
    std::array<double, 3> f{};
    if (!residual(dv, f)) {
        return -1;
    }
    const auto norm3 = [](const std::array<double, 3>& x) { return std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]); };
    for (int it = 0; it < max_iter; ++it) {
        if (norm3(f) < tol) {
            return it;
        }
        double J[3][3];
        for (int j = 0; j < 3; ++j) {
            core::Vec3 e{};
            (j == 0 ? e.x : j == 1 ? e.y : e.z) = fd_step;
            std::array<double, 3> fp{}, fm{};
            if (!residual(dv + e, fp) || !residual(dv - e, fm)) {
                return -1;
            }
            for (int i = 0; i < 3; ++i) J[i][j] = (fp[static_cast<std::size_t>(i)] - fm[static_cast<std::size_t>(i)]) / (2.0 * fd_step);
        }
        // Solve J x = -f by Cramer's rule (3 x 3).
        const auto det3 = [](double m[3][3]) {
            return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                   m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        };
        const double d = det3(J);
        if (!(std::abs(d) > 0.0) || !std::isfinite(d)) {
            return -1;
        }
        double x[3];
        for (int j = 0; j < 3; ++j) {
            double m[3][3];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) m[r][c] = (c == j) ? -f[static_cast<std::size_t>(r)] : J[r][c];
            x[j] = det3(m) / d;
        }
        // Step halving until the residual decreases.
        double lambda = 1.0;
        bool improved = false;
        for (int k = 0; k < 12; ++k, lambda *= 0.5) {
            const core::Vec3 trial = dv + lambda * core::Vec3{x[0], x[1], x[2]};
            std::array<double, 3> ft{};
            if (residual(trial, ft) && norm3(ft) < norm3(f)) {
                dv = trial;
                f = ft;
                improved = true;
                break;
            }
        }
        if (!improved) {
            return -1;
        }
    }
    return norm3(f) < tol ? max_iter : -1;
}

}  // namespace

Design design(const Spec& spec) {
    Design out;
    const GravityModel g = g2(spec);
    const double mu = g.mu;
    const double r_park = earth::kRadius + spec.park_altitude;

    // 0. Geometry from the Moon at the first-guess arrival time.
    const State ma = moon_state(g, spec.flight_time_s);
    const core::Vec3 hn = core::normalized(core::cross(ma.r, ma.v));
    const core::Vec3 uh = core::normalized(ma.r);
    const core::Vec3 wh = core::cross(hn, uh);
    core::Vec3 r1, v1;
    if (spec.state_given) {   // DC-5a: the given state (circular or not); the inclination reported from it
        if (spec.park_given) {
            out.message = "state_given and park_given exclude each other";
            return out;
        }
        r1 = spec.tli_state.r;
        v1 = spec.tli_state.v;
        const double rn = core::norm(r1), vn = core::norm(v1);
        if (!(std::isfinite(rn) && std::isfinite(vn) && rn > earth::kRadius && vn > 0.0)) {
            out.message = "TLI state: need a finite position above the Earth's surface and a velocity";
            return out;
        }
        out.park_inclination_deg = std::acos(core::normalized(core::cross(r1, v1)).z) / kDeg;
    } else if (!spec.park_given) {
        r1 = r_park * rotate_about(uh, hn, -170.0 * kDeg);
        v1 = std::sqrt(mu / r_park) * core::normalized(core::cross(hn, r1));
        out.park_inclination_deg = std::acos(hn.z) / kDeg;
    } else {   // DC-4a: the given orbit; the TLI point leads the Moon's projection on its plane
        if (!(spec.park_inclination_deg > 0.0 && spec.park_inclination_deg < 180.0) || !std::isfinite(spec.park_raan_deg) ||
            !(spec.tli_lead_deg > 0.0 && spec.tli_lead_deg < 360.0)) {
            out.message = "parking orbit: need 0 < inclination < 180 deg, a finite node and 0 < lead < 360 deg";
            return out;
        }
        const core::Vec3 pn = orbit_normal(spec.park_inclination_deg, spec.park_raan_deg);
        const core::Vec3 mp = ma.r - core::dot(ma.r, pn) * pn;
        if (core::norm(mp) < 1e-9 * core::norm(ma.r)) {
            out.message = "parking orbit: the Moon's arrival position is along the orbit normal";
            return out;
        }
        r1 = r_park * rotate_about(core::normalized(mp), pn, -spec.tli_lead_deg * kDeg);
        v1 = std::sqrt(mu / r_park) * core::normalized(core::cross(pn, r1));
        out.park_inclination_deg = spec.park_inclination_deg;
    }
    out.park = {r1, v1};

    // Target perigee radius for the entry angle, on a parabolic return:
    // h = r_ei v_ei cos(gamma) with v_ei^2 = 2 mu / r_ei, and r_p = h^2 / (2 mu).
    const double r_ei = earth::kRadius + spec.entry_altitude;
    const double cg = std::cos(spec.entry_fpa_deg * kDeg);
    const double rp_target = r_ei * cg * cg;

    const double scale = 1'000e3;  // metres in a residual unit
    const double rp_aim = kMoonRadius + spec.perilune_altitude;

    // 1. Aim-point scan.
    double best = std::numeric_limits<double>::infinity();
    core::Vec3 best_dv{};
    bool have = false;
    for (double ang = 0.0; ang < 360.0 - 1e-9; ang += spec.scan_step_deg) {
        const core::Vec3 aim = ma.r + rp_aim * (std::cos(ang * kDeg) * uh + std::sin(ang * kDeg) * wh);
        core::Vec3 dv;
        try {
            dv = lambert(r1, aim, spec.flight_time_s, mu).v1 - v1;
        } catch (const std::exception&) {
            continue;
        }
        const auto hit_aim = [&](const core::Vec3& d, std::array<double, 3>& f) {
            try {
                const State e = fly({r1, v1 + d}, 0.0, spec.flight_time_s, g);
                const core::Vec3 miss = (e.r - aim) / scale;
                f = {miss.x, miss.y, miss.z};
                return std::isfinite(f[0]) && std::isfinite(f[1]) && std::isfinite(f[2]);
            } catch (const std::exception&) {
                return false;
            }
        };
        const int it = newton(dv, hit_aim, 1e-6, 20, 1e-3);
        if (it < 0) {
            continue;
        }
        const Analysis a = analyse({r1, v1 + dv}, spec);
        if (!a.ok || a.return_perigee_radius <= 0.0) {
            continue;
        }
        const double err = std::abs(a.return_perigee_radius - rp_target);
        if (err < best) {
            best = err;
            best_dv = dv;
            out.aim_angle_deg = ang;
            out.newton_iterations[0] = it;
            have = true;
        }
    }
    if (!have) {
        out.message = "no aim point gave a trajectory that returns toward the Earth";
        return out;
    }

    // 2. Perilune altitude, perilune in the Moon's plane, return perigee radius.
    core::Vec3 dv = best_dv;
    const auto stage2 = [&](const core::Vec3& d, std::array<double, 3>& f) {
        const Analysis a = analyse({r1, v1 + d}, spec);
        if (!a.ok || a.return_perigee_radius == 0.0) {
            return false;
        }
        f = {(a.perilune.altitude - spec.perilune_altitude) / scale, a.perilune.out_of_plane / scale,
             (a.return_perigee_radius - rp_target) / scale};
        return true;
    };
    out.newton_iterations[1] = newton(dv, stage2, 1e-6, 30, 1e-4);
    if (out.newton_iterations[1] < 0) {
        out.message = "perigee targeting did not converge";
        out.dv = dv;
        out.analysis = analyse({r1, v1 + dv}, spec);
        return out;
    }

    // 3. Replace the perigee by the entry flight-path angle (1 deg = 1 residual unit).
    const auto stage3 = [&](const core::Vec3& d, std::array<double, 3>& f) {
        const Analysis a = analyse({r1, v1 + d}, spec);
        if (!a.ok || !a.entry.reached) {
            return false;
        }
        f = {(a.perilune.altitude - spec.perilune_altitude) / scale, a.perilune.out_of_plane / scale,
             a.entry.fpa_deg - spec.entry_fpa_deg};
        return true;
    };
    out.newton_iterations[2] = newton(dv, stage3, 1e-7, 30, 1e-5);
    out.dv = dv;
    out.analysis = analyse({r1, v1 + dv}, spec);
    out.converged = out.newton_iterations[2] >= 0;
    out.message = out.converged ? "converged" : "entry-angle targeting did not converge";
    if (!spec.site_given) {
        return out;
    }
    // 4. DC-6a: the site replaces the perilune conditions (entry angle in deg; along and cross in 100 km units,
    // so the tolerance 1e-5 is 1e-5 deg and 1 m).
    // Continuation: the along- and cross-track targets move from where the stage-3 design puts the site to the
    // wanted ones in steps of at most 200 km, each solved from the last; only the last uses the final tolerance.
    double along_goal = spec.site_downrange_m, cross_goal = 0.0;
    const auto stage4 = [&](const core::Vec3& d, std::array<double, 3>& f) {
        const Analysis a = analyse({r1, v1 + d}, spec);
        if (!a.ok || !a.entry.reached) {
            return false;
        }
        const SiteGeometry sg = site_geometry(a.entry.state, spec.tli_tdb_s + a.entry.t, spec.site_lat_rad, spec.site_lon_rad);
        f = {a.entry.fpa_deg - spec.entry_fpa_deg, (sg.along - along_goal) / 100e3, (sg.cross - cross_goal) / 100e3};
        return true;
    };
    double along0 = spec.site_downrange_m, cross0 = 0.0;
    if (out.analysis.entry.reached) {
        const SiteGeometry g0 = site_geometry(out.analysis.entry.state, spec.tli_tdb_s + out.analysis.entry.t,
                                              spec.site_lat_rad, spec.site_lon_rad);
        along0 = g0.along;
        cross0 = g0.cross;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(
                                      std::max(std::abs(spec.site_downrange_m - along0), std::abs(cross0)) / 200e3)));
    out.site_iterations = 0;
    for (int k = 1; k <= steps && out.site_iterations >= 0; ++k) {
        const double w = static_cast<double>(k) / steps;
        along_goal = along0 + w * (spec.site_downrange_m - along0);
        cross_goal = (1.0 - w) * cross0;
        const int it = newton(dv, stage4, k == steps ? 1e-5 : 1e-3, 30, 1e-5);
        out.site_iterations = it < 0 ? -1 : out.site_iterations + it;
    }
    out.dv = dv;
    out.analysis = analyse({r1, v1 + dv}, spec);
    if (out.analysis.entry.reached) {
        out.site = site_geometry(out.analysis.entry.state, spec.tli_tdb_s + out.analysis.entry.t, spec.site_lat_rad,
                                 spec.site_lon_rad);
    }
    out.converged = out.site_iterations >= 0;
    out.message = out.converged ? "converged" : "site targeting did not converge";
    return out;
}

SiteGeometry site_geometry(const State& entry_eci, double entry_tdb_s, double site_lat_rad, double site_lon_rad) {
    const double theta = timescale::earth_rotation_angle(timescale::utc_from_tt(entry_tdb_s));
    const State e = eci_to_ecef(entry_eci, theta);   // Earth-fixed, ground-relative velocity
    const core::Vec3 u = core::normalized(e.r);
    const core::Vec3 h = core::normalized(e.v - core::dot(e.v, u) * u);
    const core::Vec3 n = core::cross(u, h);   // left of the track
    const core::Vec3 p = core::normalized(geodetic_to_ecef({site_lat_rad, site_lon_rad, 0.0}));
    SiteGeometry g;
    g.cross = std::asin(std::clamp(core::dot(p, n), -1.0, 1.0)) * earth::kRadius;
    g.along = std::atan2(core::dot(p, h), core::dot(p, u)) * earth::kRadius;
    const Geodetic eg = ecef_to_geodetic(e.r);
    g.entry_lat_rad = eg.lat;
    g.entry_lon_rad = eg.lon;
    const core::Vec3 east = core::normalized(core::cross({0.0, 0.0, 1.0}, u));
    const core::Vec3 north = core::cross(u, east);
    g.heading_rad = std::atan2(core::dot(h, east), core::dot(h, north));
    return g;
}

core::Vec3 orbit_normal(double inclination_deg, double raan_deg) {
    const double i = inclination_deg * kDeg;
    const double o = raan_deg * kDeg;
    return {std::sin(i) * std::sin(o), -std::sin(i) * std::cos(o), std::cos(i)};
}

std::vector<double> raans_containing(double inclination_deg, const core::Vec3& m) {
    // n . m = sin i (m_x sin O - m_y cos O) + cos i m_z = 0, i.e. rho sin(O - phi) = -m_z cot i.
    const double i = inclination_deg * kDeg;
    const double rho = std::hypot(m.x, m.y);
    std::vector<double> out;
    if (!(std::sin(i) > 0.0) || rho == 0.0) return out;
    const double sv = -m.z * std::cos(i) / (std::sin(i) * rho);
    if (std::abs(sv) > 1.0) return out;
    const double phi = std::atan2(m.y, m.x);
    const auto wrap = [](double a) {
        double d = std::fmod(a / kDeg, 360.0);
        return d < 0.0 ? d + 360.0 : d;
    };
    out.push_back(wrap(phi + std::asin(sv)));
    if (std::abs(sv) < 1.0) out.push_back(wrap(phi + std::numbers::pi - std::asin(sv)));
    return out;
}

core::Vec3 moon_first_guess(const Spec& spec) { return moon_state(g2(spec), spec.flight_time_s).r; }

std::vector<Sample> trajectory(const State& s0, const Spec& spec, double step) {
    const GravityModel g = g2(spec);
    const Analysis a = analyse(s0, spec);
    const double t_end = a.entry.reached ? a.entry.t : spec.max_days * 86400.0;
    std::vector<Sample> out;
    State s = s0;
    double t = 0.0;
    out.push_back({t, s, moon_state(g, 0.0).r});
    while (t < t_end) {
        const double tn = std::min(t + step, t_end);
        s = fly(s, t, tn, g);
        t = tn;
        out.push_back({t, s, moon_state(g, t).r});
    }
    return out;
}

}  // namespace vtvl::orbit::freereturn
