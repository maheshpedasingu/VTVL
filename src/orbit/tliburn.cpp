// tliburn.cpp - see tliburn.hpp (DC-5b).
#include <string>
#include "orbit/tliburn.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vtvl::orbit::tliburn {

namespace {

constexpr double kG0 = 9.80665;

GravityModel gravity_of(const freereturn::Spec& s, double epoch_tdb_s) {   // as freereturn's g2(), at another epoch
    GravityModel g;
    g.kind = s.moon_ephemeris != nullptr && s.sun_ephemeris != nullptr ? Gravity::EarthMoonSun : Gravity::EarthMoon;
    g.epoch_tdb_s = epoch_tdb_s;
    g.moon_ephemeris = s.moon_ephemeris;
    g.sun_ephemeris = s.sun_ephemeris;
    return g;
}

}  // namespace

void Engine::validate() const {
    if (!(thrust_n > 0.0 && isp_s > 0.0 && accel_limit_g > 0.0 && throttle_min > 0.0 && throttle_min <= throttle_max &&
          throttle_max <= 1.0) ||
        !std::isfinite(thrust_n) || !std::isfinite(isp_s) || !std::isfinite(accel_limit_g)) {
        throw std::invalid_argument("tliburn::Engine: need thrust, Isp, acceleration limit > 0 and 0 < tmin <= tmax <= 1");
    }
}
double Engine::mdot() const { return thrust_n / (isp_s * kG0); }
double Engine::ve() const { return isp_s * kG0; }

Profile profile(const Engine& e, double m0, double dv) {
    e.validate();
    if (!(m0 > 0.0) || !(dv >= 0.0) || !std::isfinite(m0) || !std::isfinite(dv)) {
        throw std::invalid_argument("tliburn::profile: need m0 > 0 and dv >= 0");
    }
    const double ve = e.ve(), md = e.mdot(), a = e.accel_limit_g * kG0;
    Profile p;
    p.m0 = m0;
    p.dv = dv;
    // Phase boundaries by mass: full while F tmax / m < a, floor once F tmin / m > a.
    const double m_hold = std::min(m0, e.thrust_n * e.throttle_max / a);   // the hold starts at this mass
    const double m_floor = e.thrust_n * e.throttle_min / a;                 // the floor starts at this mass
    double left = dv;
    // 1. full
    const double dv1 = m_hold < m0 ? ve * std::log(m0 / m_hold) : 0.0;
    if (left <= dv1) {
        p.m_end = m0 * std::exp(-left / ve);
        p.t_burn = (m0 - p.m_end) / (e.throttle_max * md);
        p.t1 = p.t2 = p.t_burn;
        p.m1 = p.m2 = p.m_end;
        p.propellant = m0 - p.m_end;
        return p;
    }
    left -= dv1;
    p.m1 = m_hold;
    p.t1 = (m0 - m_hold) / (e.throttle_max * md);
    // 2. hold (only while the mass is above the floor's)
    const double dv2 = m_hold > m_floor ? ve * std::log(m_hold / m_floor) : 0.0;
    if (left <= dv2) {
        p.t_burn = p.t2 = p.t1 + left / a;
        p.m_end = p.m2 = p.m1 * std::exp(-left / ve);
        p.propellant = m0 - p.m_end;
        return p;
    }
    left -= dv2;
    p.m2 = std::min(m_hold, m_floor);
    p.t2 = p.t1 + dv2 / a;
    // 3. floor
    p.m_end = p.m2 * std::exp(-left / ve);
    p.t_burn = p.t2 + (p.m2 - p.m_end) / (e.throttle_min * md);
    p.propellant = m0 - p.m_end;
    return p;
}

double throttle(const Engine& e, const Profile& p, double t) {
    if (t < 0.0 || t > p.t_burn) return 0.0;
    // The law itself (hold the limit, clamped), from the mass: continuous at the phase boundaries, including the
    // cutoff when it falls exactly on one.
    return std::clamp(e.accel_limit_g * kG0 * mass(e, p, t) / e.thrust_n, e.throttle_min, e.throttle_max);
}

double mass(const Engine& e, const Profile& p, double t) {
    t = std::clamp(t, 0.0, p.t_burn);
    if (t <= p.t1) return p.m0 - e.throttle_max * e.mdot() * t;
    if (t <= p.t2) return p.m1 * std::exp(-e.accel_limit_g * kG0 * (t - p.t1) / e.ve());
    return p.m2 - e.throttle_min * e.mdot() * (t - p.t2);
}

double achieved_dv(const Engine& e, const Profile& p, double t) { return e.ve() * std::log(p.m0 / mass(e, p, t)); }

Flown fly(const GravityModel& g, const Engine& e, const State& s_tli, double m0, const core::Vec3& w,
          const IntegrationOptions& opt, std::vector<std::pair<double, State>>* trace, double trace_dt) {
    Flown out;
    try {
        const double dv = core::norm(w);
        if (!(dv > 0.0)) throw std::invalid_argument("tliburn::fly: need a non-zero dv");
        const core::Vec3 u = (1.0 / dv) * w;
        out.profile = profile(e, m0, dv);
        const Profile& p = out.profile;
        out.t_ignition = -0.5 * p.t_burn;
        out.t_cutoff = 0.5 * p.t_burn;
        // Coast back from the impulsive time to the ignition.
        const auto back = propagate(s_tli, 0.0, out.t_ignition, g, opt);
        if (!back.ok) throw std::runtime_error("coast to ignition: " + back.error);
        out.start = back.state;
        out.steps += back.steps;
        // The burn, split at the phase boundaries (the thrust's derivative jumps there).
        const double ti = out.t_ignition;
        const auto rhs = [&](double t, const std::array<double, 6>& y) {
            const double tb = t - ti;
            const double acc = throttle(e, p, tb) * e.thrust_n / mass(e, p, tb);
            const core::Vec3 a = gravity_acceleration(g, {y[0], y[1], y[2]}, t) + acc * u;
            return std::array<double, 6>{y[3], y[4], y[5], a.x, a.y, a.z};
        };
        std::array<double, 6> y{out.start.r.x, out.start.r.y, out.start.r.z, out.start.v.x, out.start.v.y, out.start.v.z};
        std::vector<double> cuts{ti + p.t1, ti + p.t2, ti + p.t_burn};
        if (trace != nullptr) {   // SEP-05: also stop every trace_dt for the samples
            if (!(trace_dt > 0.0)) throw std::invalid_argument("tliburn::fly: trace_dt must be > 0");
            for (double s = ti + trace_dt; s < ti + p.t_burn; s += trace_dt) cuts.push_back(s);
            std::sort(cuts.begin(), cuts.end());
            trace->clear();
            trace->emplace_back(0.0, out.start);
        }
        double t = ti;
        for (double tc : cuts) {
            if (tc <= t) continue;
            const auto r = integrate_dop853<6>(rhs, t, y, tc, opt);
            if (!r.ok) throw std::runtime_error("burn: " + r.error);
            y = r.y;
            t = tc;
            out.steps += r.steps;
            if (trace != nullptr) trace->emplace_back(t - ti, State{{y[0], y[1], y[2]}, {y[3], y[4], y[5]}});
        }
        out.end = {{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
        out.ok = true;
    } catch (const std::exception& ex) {
        out.ok = false;
        out.error = ex.what();
    }
    return out;
}

freereturn::Analysis analyse_after(const freereturn::Spec& spec, const Flown& f) {
    freereturn::Spec s = spec;
    s.tli_tdb_s = spec.tli_tdb_s + f.t_cutoff;
    return freereturn::analyse(f.end, s);
}

Design design(const freereturn::Spec& spec, const State& s_tli, double m0, const core::Vec3& dv_imp, const Engine& e,
              const std::vector<double>& site_fd_steps) {
    Design out;
    out.dv_impulsive = core::norm(dv_imp);
    const GravityModel g = gravity_of(spec, spec.tli_tdb_s);
    constexpr double scale = 1'000e3;   // as freereturn
    const double r_ei = earth::kRadius + spec.entry_altitude;
    const double cg = std::cos(spec.entry_fpa_deg * std::numbers::pi / 180.0);
    const double rp_target = r_ei * cg * cg;   // freereturn stage 2: the vacuum perigee of the wanted entry angle
    std::string why;
    // stage 0: perilune altitude, perilune in the Moon's plane, return perigee radius (defined without an entry);
    // stage 1: the perigee replaced by the entry angle. Same residuals as freereturn stages 2 and 3.
    const auto residual = [&](int stage, const core::Vec3& w, std::array<double, 3>& f, Flown* keep) {
        const Flown fl = fly(g, e, s_tli, m0, w);
        if (keep != nullptr) *keep = fl;
        if (!fl.ok) {
            why = "burn: " + fl.error;
            return false;
        }
        const freereturn::Analysis a = analyse_after(spec, fl);
        if (!a.ok || !a.perilune.found) {
            why = !a.ok ? "analysis: " + a.error : "no perilune";
            return false;
        }
        if (stage == 0) {
            if (a.return_perigee_radius == 0.0) {
                why = "no return perigee";
                return false;
            }
            f = {(a.perilune.altitude - spec.perilune_altitude) / scale, a.perilune.out_of_plane / scale,
                 (a.return_perigee_radius - rp_target) / scale};
            return true;
        }
        if (!a.entry.reached) {
            why = "no entry";
            return false;
        }
        if (spec.site_given) {   // DC-6a: the site's targets, as freereturn's final stage (units: deg, 100 km)
            const freereturn::SiteGeometry sg =
                freereturn::site_geometry(a.entry.state, spec.tli_tdb_s + fl.t_cutoff + a.entry.t, spec.site_lat_rad,
                                          spec.site_lon_rad);
            f = {a.entry.fpa_deg - spec.entry_fpa_deg, (sg.along - spec.site_downrange_m) / 100e3, sg.cross / 100e3};
            return true;
        }
        f = {(a.perilune.altitude - spec.perilune_altitude) / scale, a.perilune.out_of_plane / scale,
             a.entry.fpa_deg - spec.entry_fpa_deg};
        return true;
    };
    const auto n3 = [](const std::array<double, 3>& x) { return std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]); };
    const auto det3 = [](const double m[3][3]) {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
               m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    };
    // Newton with central differences, Cramer's rule and step halving: freereturn's method.
    const auto newton = [&](int stage, core::Vec3& w, std::array<double, 3>& f, double tol, double fd) {
        if (!residual(stage, w, f, nullptr)) return -1;
        for (int it = 0; it < 30; ++it) {
            if (n3(f) < tol) return it;
            double J[3][3];
            for (int j = 0; j < 3; ++j) {
                core::Vec3 d{};
                (j == 0 ? d.x : j == 1 ? d.y : d.z) = fd;
                std::array<double, 3> fp{}, fm{};
                if (!residual(stage, w + d, fp, nullptr) || !residual(stage, w - d, fm, nullptr)) return -1;
                for (int i = 0; i < 3; ++i)
                    J[i][j] = (fp[static_cast<std::size_t>(i)] - fm[static_cast<std::size_t>(i)]) / (2.0 * fd);
            }
            const double det = det3(J);
            if (!(std::abs(det) > 0.0) || !std::isfinite(det)) return -1;
            double x[3];
            for (int j = 0; j < 3; ++j) {
                double m[3][3];
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) m[r][c] = (c == j) ? -f[static_cast<std::size_t>(r)] : J[r][c];
                x[j] = det3(m) / det;
            }
            bool improved = false;
            double lam = 1.0;
            for (int k = 0; k < 12; ++k, lam *= 0.5) {
                const core::Vec3 trial = w + lam * core::Vec3{x[0], x[1], x[2]};
                std::array<double, 3> ft{};
                if (residual(stage, trial, ft, nullptr) && n3(ft) < n3(f)) {
                    w = trial;
                    f = ft;
                    improved = true;
                    break;
                }
            }
            if (!improved) return -1;
        }
        return n3(f) < tol ? 30 : -1;
    };
    core::Vec3 w = dv_imp;
    std::array<double, 3> f{};
    const int s0 = newton(0, w, f, 1e-6, 1e-4);    // freereturn stage 2 settings
    if (s0 < 0) {
        out.message = "finite-burn perigee targeting did not converge (" + why + ")";
        out.w = w;
        residual(0, w, f, &out.burn);
        if (out.burn.ok) out.analysis = analyse_after(spec, out.burn);
        return out;
    }
    // freereturn stage 3 or 4 settings. SEP-05 study (2026-12-05): when the line search stalls with the 1e-5 m/s
    // difference step (its Jacobian then points nowhere useful: seen once in 600 plans, at 225 deg), the stage is
    // retried from the same start with 1e-4 m/s, then 1e-6 m/s. A first attempt that converges is unchanged.
    const core::Vec3 w0 = w;
    const std::array<double, 3> f0 = f;
    int s1 = -1;
    double fd_used = 0.0;
    if (site_fd_steps.empty()) throw std::invalid_argument("tliburn::design: no difference steps");
    for (const double fd : site_fd_steps) {
        w = w0;
        f = f0;
        s1 = newton(1, w, f, spec.site_given ? 1e-5 : 1e-7, fd);
        if (s1 >= 0) {
            fd_used = fd;
            break;
        }
    }
    out.converged = s1 >= 0;
    out.iterations = out.converged ? s0 + s1 : -1;
    out.message = out.converged ? (fd_used == site_fd_steps.front() ? "converged" : "converged (difference step " + std::to_string(fd_used) + " m/s)")
                                : "finite-burn entry-angle targeting did not converge";
    out.w = w;
    out.finite_loss = core::norm(w) - out.dv_impulsive;
    if (residual(1, w, f, &out.burn)) {
        for (int i = 0; i < 3; ++i) out.residual[i] = f[static_cast<std::size_t>(i)];
    }
    if (out.burn.ok) out.analysis = analyse_after(spec, out.burn);
    return out;
}

}  // namespace vtvl::orbit::tliburn
