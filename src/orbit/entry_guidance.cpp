// entry_guidance.cpp - see entry_guidance.hpp.
#include "orbit/entry_guidance.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "core/random.hpp"
#include "orbit/constants.hpp"
#include "orbit/dop853.hpp"
#include "orbit/frames.hpp"
#include "orbit/propagator.hpp"

namespace vtvl::orbit::entry {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;
constexpr double kStep = 0.5;  // truth step: bank held constant over it [s]

core::Vec3 unit_ecef(const core::Vec3& r_eci, double theta) {
    return core::normalized(eci_to_ecef({r_eci, {}}, theta).r);
}

core::Vec3 target_unit(const GroundTarget& tg) {
    return core::normalized(geodetic_to_ecef({tg.lat, tg.lon, 0.0}));
}

double angle(const core::Vec3& a, const core::Vec3& b) {
    return std::atan2(core::norm(core::cross(a, b)), core::dot(a, b));
}

struct Prediction {
    bool reached{false};
    double downrange_miss{0.0};  // [m], + long
    double peak_g{0.0};
    double peak_q{0.0};
};

// Downrange miss of an end point relative to the target, measured along the great circle from
// the current position u0 (all unit vectors, Earth-fixed): angle(u0, end) - angle(u0, target).
double downrange(const core::Vec3& u0, const core::Vec3& ue, const core::Vec3& ut) {
    return earth::kRadius * (angle(u0, ue) - angle(u0, ut));
}

}  // namespace

GroundTarget target_downrange(const State& s0, double theta0, double range) {
    const State e = eci_to_ecef(s0, theta0);
    const core::Vec3 u = core::normalized(e.r);
    core::Vec3 h = e.v - core::dot(e.v, u) * u;  // horizontal ground-relative velocity
    h = core::normalized(h);
    const double a = range / earth::kRadius;
    const core::Vec3 p = std::cos(a) * u + std::sin(a) * h;
    const Geodetic g = ecef_to_geodetic(p * earth::kRadius);
    return {g.lat, g.lon};
}

GuidedResult fly_guided(const State& s0, double theta0, const GroundTarget& target, const GuidanceParams& gp,
                        const Vehicle& truth_vehicle, const Options& truth_options) {
    GuidedResult out;
    const core::Vec3 ut = target_unit(target);
    const double v_entry = core::norm(air_velocity(s0, truth_options));
    const double max_g = gp.limit_fraction * gp.limits.max_g;

    Options pred_opt = gp.model_options;
    pred_opt.sample = gp.predictor_sample;
    pred_opt.rtol = gp.predictor_rtol;

    // Prediction from state s at time t with bank magnitude acos(c) and sign `sign`.
    const auto predict = [&](const State& s, double t, double c, double sign) {
        ++out.predictions;
        const double bank = sign * std::acos(std::clamp(c, -1.0, 1.0));
        Options o = pred_opt;
        o.max_time = gp.model_options.max_time;
        const Result r = fly(s, bank, gp.model, o);
        Prediction p;
        p.peak_g = r.peak_g;
        p.peak_q = r.peak_heat_flux;
        const core::Vec3 u0 = unit_ecef(s.r, theta0 + earth::kRotationRate * t);
        if (r.outcome == Outcome::Captured) {
            p.reached = true;
            const core::Vec3 ue = unit_ecef(r.final_state.r, theta0 + earth::kRotationRate * (t + r.duration));
            p.downrange_miss = downrange(u0, ue, ut);
        } else {
            p.downrange_miss = 2.0e7;  // skipped out (or never ends): far too long
        }
        return p;
    };

    // Corrector: c in [-1, 1] with predicted miss 0. Secant from the last cycle's answer (the
    // miss grows with c: more lift flies longer); an end of the range is evaluated only when the
    // secant leaves it, and the answer saturates there if the miss does not change sign. Then
    // the limits: the smallest c >= the range answer whose predicted peaks are within them, by
    // bisection (8 steps: about 0.5 deg of bank), starting from the last cycle's limit answer.
    double c_last = 0.5;
    double c_limit_last = -1.0;
    const auto correct = [&](const State& s, double t, double sign) {
        const auto f = [&](double c) { return predict(s, t, c, sign); };
        double a = std::clamp(c_last, -1.0, 1.0);
        Prediction pa = f(a);
        double b = a + (pa.downrange_miss < 0.0 ? 0.05 : -0.05);
        b = std::clamp(b, -1.0, 1.0);
        Prediction pb = f(b);
        double c = b;
        for (int it = 0; it < 12 && std::abs(pb.downrange_miss) > 100.0; ++it) {
            const double fa = pa.downrange_miss, fb = pb.downrange_miss;
            double next;
            if (std::abs(fb) >= 1e7 || std::abs(fa) >= 1e7 || std::abs(fb - fa) < 1e-9) {
                next = b - 0.1;  // a skip-out prediction: less lift
            } else {
                next = b - fb * (b - a) / (fb - fa);
            }
            next = std::clamp(next, -1.0, 1.0);
            if (next == b) {
                break;  // saturated at an end of the range
            }
            a = b;
            pa = pb;
            b = next;
            pb = f(b);
            c = b;
        }
        // Limits first: raise the lift until the predicted peaks are within them.
        const auto within = [&](const Prediction& p) { return p.peak_g <= max_g && p.peak_q <= gp.max_heat_flux; };
        if (!within(pb)) {
            double lo = c, hi = 1.0;  // lo violates
            const double guess = std::max(c_limit_last, c);
            if (guess > c && within(f(guess))) {
                hi = guess;
            } else if (guess > c) {
                lo = guess;
            }
            for (int it = 0; it < 8; ++it) {
                const double m = 0.5 * (lo + hi);
                (within(f(m)) ? hi : lo) = m;
            }
            c = hi;
            c_limit_last = c;
        }
        c_last = c;
        return std::acos(c);
    };

    // Truth simulation.
    GravityModel grav;
    grav.kind = truth_options.j2 ? Gravity::J2 : Gravity::PointMass;
    IntegrationOptions io;
    io.rtol = truth_options.rtol;
    io.atol = 1e-6;
    std::array<double, 6> y{s0.r.x, s0.r.y, s0.r.z, s0.v.x, s0.v.y, s0.v.z};
    double t = 0.0;
    double sign = 1.0;
    double bank = 0.0;
    double command_mag = 0.0;
    double next_guidance = 0.0;
    double k_density = 1.0;
    bool been_below = false;
    double q_prev = 0.0;
    const double rate = gp.bank_rate_deg * kDeg * kStep;  // per step
    while (t < truth_options.max_time) {
        const State s{{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
        if (t >= next_guidance - 1e-9) {
            // Density estimate from the sensed deceleration (at the bank actually flown).
            const double sensed = core::norm(aero_loads(s, bank, truth_vehicle, truth_options).accel);
            const double modelled = core::norm(aero_loads(s, bank, gp.model, gp.model_options).accel);
            if (sensed > 0.05 * kG0 && modelled > 0.0) {
                k_density += gp.density_gain * (sensed / modelled - k_density);
                pred_opt.density_scale = gp.model_options.density_scale * k_density;
            }
            command_mag = correct(s, t, sign);
            next_guidance += gp.period;
            // Lateral: heading error to the target, positive to the right.
            const double th = theta0 + earth::kRotationRate * t;
            const State e = eci_to_ecef(s, th);
            const core::Vec3 u = core::normalized(e.r);
            const core::Vec3 north = core::normalized(core::Vec3{0, 0, 1} - u.z * u);
            const core::Vec3 east = core::cross(north, u);
            const core::Vec3 vh = e.v - core::dot(e.v, u) * u;
            const core::Vec3 tdir = ut - core::dot(ut, u) * u;
            const double az_v = std::atan2(core::dot(vh, east), core::dot(vh, north));
            const double az_t = std::atan2(core::dot(tdir, east), core::dot(tdir, north));
            const double psi = std::remainder(az_t - az_v, 2.0 * kPi);
            const double v = core::norm(air_velocity(s, truth_options));
            const double band = (gp.deadband_low_deg + (gp.deadband_high_deg - gp.deadband_low_deg) * std::min(v / v_entry, 1.0)) * kDeg;
            if (std::abs(psi) > band && psi * sign < 0.0) {
                sign = -sign;
                ++out.reversals;
            }
        }
        const double command = sign * command_mag;
        // Rate-limited actuation, held over the step; a reversal turns through zero (lift up).
        bank = bank + std::clamp(command - bank, -rate, rate);
        const double step_bank = bank;
        const Loads l0 = aero_loads(s, step_bank, truth_vehicle, truth_options);
        const double g_now = core::norm(l0.accel) / kG0;
        const double q_now = l0.rho > 0.0 ? kSuttonGraves * std::sqrt(l0.rho / truth_vehicle.nose_radius) * l0.speed * l0.speed * l0.speed : 0.0;
        out.log.push_back({t, step_bank, command, g_now, ecef_to_geodetic(s.r).h, l0.speed, s.r, s.v, q_now});
        const auto rhs = [&](double, const std::array<double, 6>& yy) {
            const State ss{{yy[0], yy[1], yy[2]}, {yy[3], yy[4], yy[5]}};
            const core::Vec3 a = gravity_acceleration(grav, ss.r) + aero_loads(ss, step_bank, truth_vehicle, truth_options).accel;
            return std::array<double, 6>{yy[3], yy[4], yy[5], a.x, a.y, a.z};
        };
        const auto r = integrate_dop853<6>(rhs, t, y, t + kStep, io);
        if (!r.ok) {
            throw std::runtime_error("entry guidance: integration failed: " + r.error);
        }
        y = r.y;
        t += kStep;
        const State sn{{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
        const Loads l1 = aero_loads(sn, step_bank, truth_vehicle, truth_options);
        const double gn = core::norm(l1.accel) / kG0;
        const double qn = l1.rho > 0.0 ? kSuttonGraves * std::sqrt(l1.rho / truth_vehicle.nose_radius) * l1.speed * l1.speed * l1.speed : 0.0;
        out.peak_g = std::max(out.peak_g, gn);
        out.peak_heat_flux = std::max(out.peak_heat_flux, qn);
        out.heat_load += 0.5 * (q_prev + qn) * kStep;
        q_prev = qn;
        const double h = ecef_to_geodetic(sn.r).h;
        if (h < truth_options.interface_altitude - 1.0) {
            been_below = true;
        }
        if (h < truth_options.capture_altitude) {
            out.reached = true;
            out.outcome = Outcome::Captured;
            break;
        }
        if (been_below && h > truth_options.interface_altitude && core::dot(sn.r, sn.v) > 0.0) {
            out.outcome = Outcome::SkippedOut;
            break;
        }
    }
    out.duration = t;
    out.density_estimate = k_density;
    out.final_state = {{y[0], y[1], y[2]}, {y[3], y[4], y[5]}};
    // Miss at the end of entry guidance, in the Earth-fixed frame.
    const double th = theta0 + earth::kRotationRate * t;
    const core::Vec3 ue = unit_ecef(out.final_state.r, th);
    const core::Vec3 u0 = unit_ecef(s0.r, theta0);
    out.miss = earth::kRadius * angle(ue, ut);
    out.downrange_miss = downrange(u0, ue, ut);
    const core::Vec3 n = core::normalized(core::cross(u0, ut));  // target-line normal (left side)
    out.crossrange_miss = -earth::kRadius * std::asin(std::clamp(core::dot(ue, n), -1.0, 1.0));
    return out;
}

std::vector<CampaignRun> campaign(const State& reference, double theta0, double nominal_fpa_deg, double range, int n,
                                  std::uint64_t seed, const Dispersions& d, const GuidanceParams& gp) {
    const State nominal = with_flight_path_angle(reference, nominal_fpa_deg * kDeg);
    const GroundTarget target = target_downrange(nominal, theta0, range);
    std::vector<CampaignRun> runs;
    for (int k = 0; k < n; ++k) {
        core::Rng rng(seed, static_cast<std::uint64_t>(k));  // one stream per run: runs are independent
        const auto sym = [&rng](double half) { return (2.0 * rng.uniform() - 1.0) * half; };
        CampaignRun run{};
        run.fpa_deg = nominal_fpa_deg + sym(d.fpa_deg);
        run.density_scale = 1.0 + sym(d.density);
        run.ld_scale = 1.0 + sym(d.lift_to_drag);
        run.beta_scale = 1.0 + sym(d.ballistic);
        Vehicle truth = gp.model;
        truth.lift_to_drag *= run.ld_scale;
        truth.ballistic_coefficient *= run.beta_scale;
        Options truth_opt = gp.model_options;
        truth_opt.density_scale *= run.density_scale;
        run.result = fly_guided(with_flight_path_angle(reference, run.fpa_deg * kDeg), theta0, target, gp, truth, truth_opt);
        run.result.log.clear();  // keep the campaign small
        runs.push_back(run);
    }
    return runs;
}

}  // namespace vtvl::orbit::entry
