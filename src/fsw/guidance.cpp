#include "fsw/guidance.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace vtvl::fsw {

namespace {

constexpr double kG0 = 9.80665;  // standard gravity, for Isp [m/s^2]

double interpolate(const std::vector<double>& x, const std::vector<double>& y, double at) {
    if (at <= x.front()) {
        return y.front();
    }
    if (at >= x.back()) {
        return y.back();
    }
    const auto it = std::upper_bound(x.begin(), x.end(), at);
    const auto i = static_cast<std::size_t>(it - x.begin());
    const double s = (at - x[i - 1]) / (x[i] - x[i - 1]);
    return y[i - 1] + s * (y[i] - y[i - 1]);
}

struct PState {
    core::Vec3 r;
    core::Vec3 v;
    double m;
    double eta;
};

PState add(const PState& a, const PState& d, double h) {
    return {a.r + h * d.r, a.v + h * d.v, a.m + h * d.m, a.eta + h * d.eta};
}

std::string fmt(const char* f, double a, double b) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}

}  // namespace

ApogeePrediction predict_apogee(const PredictorInput& in, const PredictorModel& m, const StdAtmosphere& atm) {
    const double c_vac = m.isp_vacuum_s * kG0;
    const auto deriv = [&](const PState& s) {
        const StdAtmospherePoint a = atm.at(s.r.z);
        const bool burning = s.eta > m.shutdown_complete_throttle;
        const double eta = burning ? s.eta : 0.0;
        const double mdot = eta * m.mass_flow_max_kg_s;
        const double thrust = burning ? std::max(0.0, mdot * c_vac - a.pressure_pa * m.nozzle_exit_area_m2) : 0.0;
        const double speed = core::norm(s.v);
        const double mach = a.speed_of_sound_m_s > 0.0 ? speed / a.speed_of_sound_m_s : 0.0;
        const double q_s = 0.5 * a.density_kg_m3 * speed * m.reference_area_m2 * interpolate(m.mach, m.cd, mach);
        const double rz = m.earth_radius_m / (m.earth_radius_m + s.r.z);
        const core::Vec3 acc =
            (1.0 / s.m) * (thrust * in.thrust_dir_L - q_s * s.v) - core::Vec3{0.0, 0.0, m.gravity_m_s2 * rz * rz};
        const double eta_dot =
            burning ? std::clamp(-s.eta / m.throttle_time_constant_s, -m.throttle_slew_rate_per_s,
                                 m.throttle_slew_rate_per_s)
                    : 0.0;
        return PState{s.v, acc, -mdot, eta_dot};
    };

    ApogeePrediction out;
    PState s{in.r_L, in.v_L, in.mass_kg, in.eta};
    double t = 0.0;
    if (s.v.z <= 0.0) {
        out.apogee_m = s.r.z;
        return out;
    }
    for (int k = 0; k < 100000; ++k) {
        const double h = (s.eta > m.shutdown_complete_throttle) ? m.tailoff_step_s : m.coast_step_s;
        const PState k1 = deriv(s);
        const PState k2 = deriv(add(s, k1, h / 2));
        const PState k3 = deriv(add(s, k2, h / 2));
        const PState k4 = deriv(add(s, k3, h));
        PState n = s;
        n.r = s.r + (h / 6.0) * (k1.r + 2.0 * k2.r + 2.0 * k3.r + k4.r);
        n.v = s.v + (h / 6.0) * (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v);
        n.m = s.m + (h / 6.0) * (k1.m + 2.0 * k2.m + 2.0 * k3.m + k4.m);
        n.eta = s.eta + (h / 6.0) * (k1.eta + 2.0 * k2.eta + 2.0 * k3.eta + k4.eta);
        if (n.eta <= m.shutdown_complete_throttle) {
            n.eta = 0.0;
        }
        ++out.steps;
        if (n.v.z <= 0.0) {
            // v_z linear over the step: it reaches zero at tau; z gains v_z0 tau / 2.
            const double tau = h * s.v.z / (s.v.z - n.v.z);
            out.apogee_m = s.r.z + 0.5 * s.v.z * tau;
            out.time_to_apogee_s = t + tau;
            return out;
        }
        s = n;
        t += h;
    }
    out.apogee_m = s.r.z;  // not reached (cannot happen for a hop; kept finite)
    out.time_to_apogee_s = t;
    return out;
}

const char* phase_name(interfaces::FlightPhase p) {
    using interfaces::FlightPhase;
    switch (p) {
        case FlightPhase::PadHold: return "PadHold";
        case FlightPhase::Burn: return "Burn";
        case FlightPhase::Coast: return "Coast";
        case FlightPhase::Ignition: return "Ignition";
        case FlightPhase::VerticalRise: return "VerticalRise";
        case FlightPhase::PitchOver: return "PitchOver";
        case FlightPhase::PoweredAscent: return "PoweredAscent";
        case FlightPhase::Descent: return "Descent";
        case FlightPhase::Abort: return "Abort";
    }
    return "Unknown";
}

HopGuidance::HopGuidance(GuidanceConfig cfg) : cfg_(std::move(cfg)), atm_(cfg_.model.earth_radius_m) {}

void HopGuidance::go(interfaces::FlightPhase to, const std::string& guard, GuidanceOutput& out) {
    out.events.push_back(std::string("guidance ") + phase_name(phase_) + " -> " + phase_name(to) + ": " + guard);
    phase_ = to;
}

double HopGuidance::tilt_reference(double t) const {
    using interfaces::FlightPhase;
    if (phase_ == FlightPhase::PitchOver) {
        return std::min(cfg_.pitch_angle_rad, cfg_.pitch_rate_rad_s * (t - t_pitch_start_));
    }
    if (phase_ == FlightPhase::PoweredAscent || phase_ == FlightPhase::Coast || phase_ == FlightPhase::Descent) {
        return (t_pitch_start_ > 0.0) ? cfg_.pitch_angle_rad : 0.0;
    }
    return 0.0;
}

GuidanceOutput HopGuidance::step(const GuidanceInput& in) {
    using interfaces::FlightPhase;
    GuidanceOutput out;
    const double t = in.t_s;
    const double g = cfg_.model.gravity_m_s2;

    // ---- Transitions (at most one chain per cycle, each logged with its guard).
    if (phase_ == FlightPhase::PadHold && t >= cfg_.ignition_time_s) {
        if (in.valid) {
            go(FlightPhase::Ignition, fmt("t %.3f s >= ignition time %.3f s, navigation valid", t, cfg_.ignition_time_s),
               out);
            t_ignition_ = t;
        } else if (!nav_wait_logged_) {
            out.events.push_back("guidance PadHold: ignition held, navigation not valid");
            nav_wait_logged_ = true;
        }
    }
    if (phase_ == FlightPhase::Ignition) {
        if (in.valid && in.v_L.z >= cfg_.liftoff_speed_m_s) {
            go(FlightPhase::VerticalRise,
               fmt("vertical speed %.3f m/s >= liftoff speed %.3f m/s", in.v_L.z, cfg_.liftoff_speed_m_s), out);
        } else if (t - t_ignition_ >= cfg_.liftoff_timeout_s) {
            go(FlightPhase::Abort,
               fmt("no liftoff %.3f s after ignition command (timeout %.3f s)", t - t_ignition_,
                   cfg_.liftoff_timeout_s),
               out);
        }
    }
    if (phase_ == FlightPhase::VerticalRise && in.valid && in.r_L.z >= cfg_.pitch_start_altitude_m) {
        go(FlightPhase::PitchOver,
           fmt("altitude %.3f m >= pitch start altitude %.3f m", in.r_L.z, cfg_.pitch_start_altitude_m), out);
        t_pitch_start_ = t;
    }
    if (phase_ == FlightPhase::PitchOver && tilt_reference(t) >= cfg_.pitch_angle_rad) {
        go(FlightPhase::PoweredAscent,
           fmt("reference tilt %.4f rad >= pitch angle %.4f rad", tilt_reference(t), cfg_.pitch_angle_rad), out);
    }
    const bool powered_flight = phase_ == FlightPhase::VerticalRise || phase_ == FlightPhase::PitchOver ||
                                phase_ == FlightPhase::PoweredAscent;
    if (powered_flight && in.valid) {
        // Cut-off guards. The reserve is checked first: it protects the landing.
        if (in.usable_propellant_kg <= cfg_.propellant_reserve_kg) {
            go(FlightPhase::Coast,
               fmt("usable propellant %.1f kg <= reserve %.1f kg (cutoff)", in.usable_propellant_kg,
                   cfg_.propellant_reserve_kg),
               out);
        } else {
            const double vz = std::max(0.0, in.v_L.z);
            const double cheap = in.r_L.z + vz * vz / (2.0 * g);
            if (cheap >= cfg_.predictor_gate_fraction * cfg_.target_apogee_m) {
                PredictorInput pi;
                pi.r_L = in.r_L;
                pi.v_L = in.v_L;
                pi.thrust_dir_L = core::rotate(in.q_LB, core::Vec3{1.0, 0.0, 0.0});
                pi.mass_kg = cfg_.table.at(in.usable_propellant_kg).mass_kg;
                pi.eta = cfg_.throttle;
                out.predicted_apogee_m = predict_apogee(pi, cfg_.model, atm_).apogee_m;
                if (out.predicted_apogee_m >= cfg_.target_apogee_m) {
                    go(FlightPhase::Coast,
                       fmt("predicted apogee %.2f m >= target %.2f m (cutoff)", out.predicted_apogee_m,
                           cfg_.target_apogee_m),
                       out);
                }
            }
        }
    }
    if (phase_ == FlightPhase::Coast && in.valid && in.v_L.z < 0.0) {
        go(FlightPhase::Descent, fmt("vertical speed %.3f m/s < 0 at altitude %.2f m (apogee)", in.v_L.z, in.r_L.z),
           out);
    }

    // ---- Outputs of the current phase.
    out.phase = phase_;
    const bool engine_on = phase_ == FlightPhase::Ignition || phase_ == FlightPhase::VerticalRise ||
                           phase_ == FlightPhase::PitchOver || phase_ == FlightPhase::PoweredAscent;
    out.throttle = engine_on ? cfg_.throttle : 0.0;
    out.attitude_control = phase_ == FlightPhase::VerticalRise || phase_ == FlightPhase::PitchOver ||
                           phase_ == FlightPhase::PoweredAscent || phase_ == FlightPhase::Coast ||
                           phase_ == FlightPhase::Descent;
    const double phi = tilt_reference(t);
    const core::Vec3 axis{-std::sin(cfg_.pitch_azimuth_rad), std::cos(cfg_.pitch_azimuth_rad), 0.0};
    out.q_LB_ref = core::from_axis_angle(axis, phi) * fsw_upright_attitude();
    if (phase_ == FlightPhase::PitchOver && phi < cfg_.pitch_angle_rad) {
        out.w_B_ref = cfg_.pitch_rate_rad_s * core::inverse_rotate(out.q_LB_ref, axis);
    }
    return out;
}

}  // namespace vtvl::fsw
