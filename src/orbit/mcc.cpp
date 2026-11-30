// mcc.cpp - see mcc.hpp (DC-5c).
#include "orbit/mcc.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "orbit/frames.hpp"

namespace vtvl::orbit::mcc {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kSample = 1800.0;   // as freereturn's analysis

GravityModel gravity_of(const freereturn::Spec& s, double epoch_tdb_s) {
    GravityModel g;
    g.kind = s.moon_ephemeris != nullptr && s.sun_ephemeris != nullptr ? Gravity::EarthMoonSun : Gravity::EarthMoon;
    g.epoch_tdb_s = epoch_tdb_s;
    g.moon_ephemeris = s.moon_ephemeris;
    g.sun_ephemeris = s.sun_ephemeris;
    return g;
}

State fly(const State& s, double t0, double t1, const GravityModel& g) {   // as freereturn's fly()
    if (t1 == t0) return s;
    IntegrationOptions opt;
    opt.max_steps = 20'000;
    const auto r = propagate(s, t0, t1, g, opt);
    if (!r.ok) throw std::runtime_error("mcc: propagation failed: " + r.error);
    return r.state;
}

double altitude(const core::Vec3& r) { return ecef_to_geodetic(r).h; }   // rotation about z keeps h

// Illinois root finder to 1e-6 s: the same as freereturn's.
template <class F>
double root(double a, double b, double fa, double fb, F&& f) {
    int side = 0;
    for (int it = 0; it < 100; ++it) {
        const double c = (a * fb - b * fa) / (fb - fa);
        if (b - a < 1e-6) return c;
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
        if (fc == 0.0 || std::abs(b - a) < 1e-6) return c;
    }
    return 0.5 * (a + b);
}

// The return branch of freereturn::analyse, from a state already past the perilune.
Outcome after_perilune(const State& s0, const GravityModel& g, const freereturn::Spec& spec) {
    Outcome out;
    const double t_end = spec.max_days * 86400.0;
    State s = s0;
    double t = 0.0;
    while (t < t_end) {
        const double t_next = std::min(t + kSample, t_end);
        const State s_next = fly(s, t, t_next, g);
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
        const double h0 = altitude(s.r) - spec.entry_altitude;
        const double h1 = altitude(s_low.r) - spec.entry_altitude;
        if (!out.entry_reached && h0 > 0.0 && h1 <= 0.0) {
            const double te = root(t, t_low, h0, h1, [&](double m) { return altitude(fly(s, t, m, g).r) - spec.entry_altitude; });
            const State se = fly(s, t, te, g);
            out.entry_reached = true;
            out.entry_t = te;
            out.entry_state = se;
            out.entry_speed = core::norm(se.v);
            out.entry_fpa_deg = std::asin(core::dot(se.r, se.v) / (core::norm(se.r) * out.entry_speed)) / kDeg;
        }
        if (perigee_here || core::norm(s_next.r) < 0.5 * earth::kRadius) break;
        s = s_next;
        t = t_next;
    }
    out.ok = out.entry_reached || out.return_perigee_radius > 0.0;
    if (!out.ok) out.error = "no return perigee or entry within the time limit";
    return out;
}

}  // namespace

Outcome evaluate(const State& s, double epoch_tdb_s, const freereturn::Spec& spec, bool before_perilune) {
    Outcome out;
    try {
        if (before_perilune) {
            freereturn::Spec sp = spec;
            sp.tli_tdb_s = epoch_tdb_s;
            const freereturn::Analysis a = freereturn::analyse(s, sp);
            out.ok = a.ok;
            out.error = a.error;
            out.perilune_found = a.perilune.found;
            out.perilune_t = a.perilune.t;
            out.perilune_altitude = a.perilune.altitude;
            out.perilune_out_of_plane = a.perilune.out_of_plane;
            out.perilune_energy = a.perilune.energy;
            out.return_perigee_radius = a.return_perigee_radius;
            out.entry_reached = a.entry.reached;
            out.entry_t = a.entry.t;
            out.entry_speed = a.entry.speed;
            out.entry_fpa_deg = a.entry.fpa_deg;
            out.entry_state = a.entry.state;
        } else {
            out = after_perilune(s, gravity_of(spec, epoch_tdb_s), spec);
        }
        out.entry_tdb_s = epoch_tdb_s + out.entry_t;
    } catch (const std::exception& e) {
        out.ok = false;
        out.error = e.what();
    }
    return out;
}

Correction solve(const State& s, double epoch_tdb_s, const freereturn::Spec& spec, bool before_perilune,
                 const Tolerances& tol, const Aim& aim) {
    Correction out;
    const double r_ei = earth::kRadius + spec.entry_altitude;
    const double cg = std::cos(spec.entry_fpa_deg * kDeg);
    const double rp_target = r_ei * cg * cg;   // freereturn stage 2
    const bool cross_only = spec.site_given && spec.site_cross_only;
    const std::size_t m_req = spec.site_given ? (cross_only && !before_perilune ? 2 : 3) : (before_perilune ? 2 : 1);
    std::size_t m = m_req;
    // Residuals in units of their tolerance, so one norm judges them all.
    const auto residual = [&](const core::Vec3& dv, bool use_fpa, std::array<double, 3>& f) {
        const Outcome o = evaluate({s.r, s.v + dv}, epoch_tdb_s, spec, before_perilune);
        if (!o.ok || (before_perilune && !o.perilune_found)) return false;
        if (before_perilune && o.perilune_altitude < 0.0) return false;   // through the Moon: not a trajectory
        f = {0.0, 0.0, 0.0};
        if (!use_fpa) {   // the perigee stage (DC-5c: with the perilune altitude before the perilune)
            if (o.return_perigee_radius == 0.0) return false;
            const double fp = (o.return_perigee_radius - rp_target) / (tol.fpa_deg * 1e3);   // 1e-5 deg ~ 10 m
            if (before_perilune && !spec.site_given) {
                f = {(o.perilune_altitude - spec.perilune_altitude) / tol.altitude_m, fp, 0.0};
            } else {
                f[0] = fp;
            }
            return true;
        }
        if (!o.entry_reached) return false;
        const double fa = (o.entry_fpa_deg - spec.entry_fpa_deg) / tol.fpa_deg;
        if (spec.site_given) {
            const freereturn::SiteGeometry sg =
                freereturn::site_geometry(o.entry_state, o.entry_tdb_s, spec.site_lat_rad, spec.site_lon_rad);
            if (cross_only) {   // sensitivity: along-track free; the perilune altitude kept before the perilune
                f = before_perilune
                        ? std::array<double, 3>{(o.perilune_altitude - spec.perilune_altitude) / tol.altitude_m, fa,
                                                sg.cross / tol.site_m}
                        : std::array<double, 3>{fa, sg.cross / tol.site_m, 0.0};
            } else {
                f = {fa, (sg.along - spec.site_downrange_m) / tol.site_m, sg.cross / tol.site_m};
            }
        } else if (before_perilune) {
            f = {(o.perilune_altitude - spec.perilune_altitude) / tol.altitude_m, fa, 0.0};
        } else {
            f = {fa, 0.0, 0.0};
        }
        return true;
    };
    const auto norm = [&](const std::array<double, 3>& f) {
        double q = 0.0;
        for (std::size_t i = 0; i < m; ++i) q += f[i] * f[i];
        return std::sqrt(q);
    };
    std::array<double, 3> f{};
    // The aim point: the dv that brings the spacecraft to the nominal position at the aim time (Newton on the
    // three position components; propagation only, so always evaluable).
    const auto aim_guess = [&](core::Vec3& dv) {
        const GravityModel g = gravity_of(spec, epoch_tdb_s);
        const double ta = aim.t_tdb_s - epoch_tdb_s;
        const auto pos = [&](const core::Vec3& d) { return fly({s.r, s.v + d}, 0.0, ta, g).r - aim.r; };
        try {
            core::Vec3 e0 = pos(dv);
            for (int it = 0; it < 20 && core::norm(e0) > 100.0; ++it) {   // 100 m: only a starting point
                double J[3][3];
                for (int j = 0; j < 3; ++j) {
                    core::Vec3 h{};
                    (j == 0 ? h.x : j == 1 ? h.y : h.z) = tol.fd_mps;
                    const core::Vec3 dp = (1.0 / (2.0 * tol.fd_mps)) * (pos(dv + h) - pos(dv - h));
                    J[0][j] = dp.x;
                    J[1][j] = dp.y;
                    J[2][j] = dp.z;
                }
                const auto det3 = [](const double a[3][3]) {
                    return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                           a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
                };
                const double det = det3(J);
                if (!(std::abs(det) > 0.0) || !std::isfinite(det)) break;
                const double rhs[3] = {-e0.x, -e0.y, -e0.z};
                double x[3];
                for (int j = 0; j < 3; ++j) {
                    double a[3][3];
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c) a[r][c] = (c == j) ? rhs[r] : J[r][c];
                    x[j] = det3(a) / det;
                }
                dv = dv + core::Vec3{x[0], x[1], x[2]};
                e0 = pos(dv);
            }
            return true;
        } catch (const std::exception&) {
            return false;
        }
    };
    // Targeting of the requirements from a starting dv: stage 0 on the perigee while the trajectory misses the
    // entry interface, then stage 1 on the entry angle. Returns false if the start cannot be evaluated.
    int iterations = 0;
    const auto target = [&](core::Vec3& dv) {
        for (int stage = 0; stage < 2; ++stage) {
            const bool use_fpa = stage == 1;
            m = use_fpa ? m_req : (before_perilune && !spec.site_given ? 2 : 1);
            if (!residual(dv, use_fpa, f)) {
                if (!use_fpa) continue;   // the perigee may be undefined when the entry is already reached: go on
                return false;
            }
            if (!use_fpa) {
                const Outcome o = evaluate({s.r, s.v + dv}, epoch_tdb_s, spec, before_perilune);
                if (o.entry_reached) continue;   // already entering: go straight to the entry conditions
            }
            const double stop = use_fpa ? 1.0 : 1e3;   // the perigee stage only needs to bring the entry into reach
            for (int it = 0; it < 30 && norm(f) >= stop; ++it, ++iterations) {
                double J[3][3] = {};
                for (int j = 0; j < 3; ++j) {
                    core::Vec3 e{};
                    (j == 0 ? e.x : j == 1 ? e.y : e.z) = tol.fd_mps;
                    std::array<double, 3> fp{}, fm{};
                    if (!residual(dv + e, use_fpa, fp) || !residual(dv - e, use_fpa, fm)) {
                        return true;   // keep the best so far
                    }
                    for (std::size_t i = 0; i < m; ++i) J[i][j] = (fp[i] - fm[i]) / (2.0 * tol.fd_mps);
                }
                // Minimum-norm step x = -J^T (J J^T)^-1 f. One and two conditions: the closed forms of DC-5c (kept
                // so its results reproduce bit for bit); three (DC-6a, the site): Gaussian elimination, then exact.
                double y[3] = {0.0, 0.0, 0.0};
                if (m == 1) {
                    const double a = J[0][0] * J[0][0] + J[0][1] * J[0][1] + J[0][2] * J[0][2];
                    if (!(a > 0.0)) break;
                    y[0] = -f[0] / a;
                } else if (m == 2) {
                    double A2[2][2];
                    for (int i = 0; i < 2; ++i)
                        for (int k = 0; k < 2; ++k) A2[i][k] = J[i][0] * J[k][0] + J[i][1] * J[k][1] + J[i][2] * J[k][2];
                    const double det = A2[0][0] * A2[1][1] - A2[0][1] * A2[1][0];
                    if (!(std::abs(det) > 0.0) || !std::isfinite(det)) break;
                    y[0] = (-f[0] * A2[1][1] + f[1] * A2[0][1]) / det;
                    y[1] = (-f[1] * A2[0][0] + f[0] * A2[1][0]) / det;
                } else {
                    double A[3][4] = {};
                    for (std::size_t i = 0; i < 3; ++i) {
                        for (std::size_t k = 0; k < 3; ++k) A[i][k] = J[i][0] * J[k][0] + J[i][1] * J[k][1] + J[i][2] * J[k][2];
                        A[i][3] = -f[i];
                    }
                    bool singular = false;
                    for (std::size_t c = 0; c < 3 && !singular; ++c) {
                        std::size_t piv = c;
                        for (std::size_t r = c + 1; r < 3; ++r)
                            if (std::abs(A[r][c]) > std::abs(A[piv][c])) piv = r;
                        if (!(std::abs(A[piv][c]) > 0.0) || !std::isfinite(A[piv][c])) {
                            singular = true;
                            break;
                        }
                        for (int k = 0; k < 4; ++k) std::swap(A[c][k], A[piv][k]);
                        for (std::size_t r = 0; r < 3; ++r) {
                            if (r == c) continue;
                            const double q = A[r][c] / A[c][c];
                            for (std::size_t k = c; k < 4; ++k) A[r][k] -= q * A[c][k];
                        }
                    }
                    if (singular) break;
                    for (std::size_t i = 0; i < 3; ++i) y[i] = A[i][3] / A[i][i];
                }
                core::Vec3 x{};
                for (std::size_t i = 0; i < m; ++i) x = x + y[i] * core::Vec3{J[i][0], J[i][1], J[i][2]};
                bool improved = false;
                double lam = 1.0;
                for (int k = 0; k < 12; ++k, lam *= 0.5) {
                    std::array<double, 3> ft{};
                    if (residual(dv + lam * x, use_fpa, ft) && norm(ft) < norm(f)) {
                        dv = dv + lam * x;
                        f = ft;
                        improved = true;
                        break;
                    }
                }
                if (!improved) break;
            }
        }
        return true;
    };
    const auto meets = [&](const Outcome& o) {
        if (!(o.ok && o.entry_reached && std::abs(o.entry_fpa_deg - spec.entry_fpa_deg) < tol.fpa_deg)) return false;
        if (spec.site_given) {
            const freereturn::SiteGeometry sg =
                freereturn::site_geometry(o.entry_state, o.entry_tdb_s, spec.site_lat_rad, spec.site_lon_rad);
            if (cross_only) {
                return std::abs(sg.cross) < tol.site_m &&
                       (!before_perilune || (o.perilune_found &&
                                             std::abs(o.perilune_altitude - spec.perilune_altitude) < tol.altitude_m));
            }
            return std::abs(sg.along - spec.site_downrange_m) < tol.site_m && std::abs(sg.cross) < tol.site_m;
        }
        return !before_perilune ||
               (o.perilune_found && std::abs(o.perilune_altitude - spec.perilune_altitude) < tol.altitude_m);
    };
    // First from no correction; if that start cannot be evaluated or does not converge, also from the aim point;
    // keep the candidate that meets the requirements with the smaller dv (or the one that meets them).
    core::Vec3 dv{};
    const bool zero_ok = target(dv);
    Outcome o_zero = zero_ok ? evaluate({s.r, s.v + dv}, epoch_tdb_s, spec, before_perilune) : Outcome{};
    if (!(zero_ok && meets(o_zero)) && aim.given) {
        core::Vec3 da{};
        if (aim_guess(da) && target(da)) {
            const Outcome o_aim = evaluate({s.r, s.v + da}, epoch_tdb_s, spec, before_perilune);
            const bool take = meets(o_aim) && (!(zero_ok && meets(o_zero)) || core::norm(da) < core::norm(dv));
            if (take || !zero_ok) {
                dv = da;
                out.used_aim = true;
            }
        }
    } else if (!zero_ok) {
        out.message = "the corrected trajectory cannot be evaluated";
        out.iterations = iterations;
        return out;
    }
    out.iterations = iterations;
    out.dv = dv;
    out.predicted = evaluate({s.r, s.v + dv}, epoch_tdb_s, spec, before_perilune);
    out.converged = meets(out.predicted);
    out.message = out.converged ? "converged" : "correction targeting did not converge";
    return out;
}

}  // namespace vtvl::orbit::mcc
