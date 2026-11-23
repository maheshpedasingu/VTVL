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

std::string fmt(const char* f, double a) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a);
    return buf;
}

std::string fmt(const char* f, double a, double b) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}

std::string fmt(const char* f, double a, double b, double c) {
    char buf[200];
    std::snprintf(buf, sizeof buf, f, a, b, c);
    return buf;
}

}  // namespace

ApogeePrediction predict_apogee(const PredictorInput& in, const PredictorModel& m, const StdAtmosphere& atm) {
    const double c_vac = m.isp_vacuum_s * kG0;
    const auto deriv = [&](const PState& s) {
        const StdAtmospherePoint a = atm.at(s.r.z);
        const bool burning = in.eta_final > 0.0 || s.eta > m.shutdown_complete_throttle;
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
            burning ? std::clamp((in.eta_final - s.eta) / m.throttle_time_constant_s, -m.throttle_slew_rate_per_s,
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
        const bool settling = in.eta_final > 0.0 ? std::abs(s.eta - in.eta_final) > 1e-3
                                                 : s.eta > m.shutdown_complete_throttle;
        const double h = settling ? m.tailoff_step_s : m.coast_step_s;
        const PState k1 = deriv(s);
        const PState k2 = deriv(add(s, k1, h / 2));
        const PState k3 = deriv(add(s, k2, h / 2));
        const PState k4 = deriv(add(s, k3, h));
        PState n = s;
        n.r = s.r + (h / 6.0) * (k1.r + 2.0 * k2.r + 2.0 * k3.r + k4.r);
        n.v = s.v + (h / 6.0) * (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v);
        n.m = s.m + (h / 6.0) * (k1.m + 2.0 * k2.m + 2.0 * k3.m + k4.m);
        n.eta = s.eta + (h / 6.0) * (k1.eta + 2.0 * k2.eta + 2.0 * k3.eta + k4.eta);
        if (in.eta_final <= 0.0 && n.eta <= m.shutdown_complete_throttle) {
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
        case FlightPhase::LandingBurn: return "LandingBurn";
        case FlightPhase::TerminalDescent: return "TerminalDescent";
        case FlightPhase::Landed: return "Landed";
    }
    return "Unknown";
}

HopGuidance::HopGuidance(GuidanceConfig cfg)
    : cfg_(std::move(cfg)),
      isp_design_s_(cfg_.model.isp_vacuum_s),
      design_throttle_(cfg_.landing.design_throttle),
      atm_(cfg_.model.earth_radius_m) {}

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
            // With the engine kept lit, the minimum thrust offsets part of gravity.
            const double g_eff =
                cfg_.keep_engine_lit
                    ? std::max(0.1 * g, g - min_thrust_accel(cfg_.table.at(in.usable_propellant_kg).mass_kg))
                    : g;
            const double cheap = in.r_L.z + vz * vz / (2.0 * g_eff);
            if (cheap >= cfg_.predictor_gate_fraction * cfg_.target_apogee_m) {
                PredictorInput pi;
                pi.r_L = in.r_L;
                pi.v_L = in.v_L;
                // Thrust along the body axis; with the engine kept lit, guidance holds the
                // VERTICAL thrust at its minimum value through the coast (it tilts by
                // raising the throttle), so the predictor uses a vertical thrust.
                pi.thrust_dir_L = cfg_.keep_engine_lit ? core::Vec3{0.0, 0.0, 1.0}
                                                       : core::rotate(in.q_LB, core::Vec3{1.0, 0.0, 0.0});
                pi.mass_kg = cfg_.table.at(in.usable_propellant_kg).mass_kg;
                pi.eta = cfg_.throttle;
                pi.eta_final = cfg_.keep_engine_lit ? cfg_.throttle_min : 0.0;
                out.predicted_apogee_m = predict_apogee(pi, cfg_.model, atm_).apogee_m;
                if (out.predicted_apogee_m >= cfg_.target_apogee_m) {
                    go(FlightPhase::Coast,
                       fmt(cfg_.keep_engine_lit ? "predicted apogee %.2f m >= target %.2f m (throttle to minimum)"
                                                : "predicted apogee %.2f m >= target %.2f m (cutoff)",
                           out.predicted_apogee_m, cfg_.target_apogee_m),
                       out);
                }
            }
        }
    }
    if (phase_ == FlightPhase::Coast && in.valid && in.v_L.z < 0.0) {
        go(FlightPhase::Descent, fmt("vertical speed %.3f m/s < 0 at altitude %.2f m (apogee)", in.v_L.z, in.r_L.z),
           out);
    }

    // ---- Landing transitions (Phase 7b).
    const LandingConfig& L = cfg_.landing;
    if (L.enabled && in.valid) {
        const double h = foot_height(in.r_L.z, in.usable_propellant_kg);
        if (phase_ == FlightPhase::Descent) {
            // Free-fall the estimate over the start lead time, then ask whether the
            // design deceleration is now needed to stop at h_f with speed v_f.
            // (Engine kept lit: the lead is only the throttle-up, and the minimum thrust
            // keeps acting during it.)
            const double mass = cfg_.table.at(in.usable_propellant_kg).mass_kg;
            const double tl = start_lead_time();
            const double a0 = cfg_.keep_engine_lit ? min_thrust_accel(mass) - g : -g;
            const double vz1 = in.v_L.z + a0 * tl;
            const double h1 = h + in.v_L.z * tl + 0.5 * a0 * tl * tl;
            const double a_d = design_deceleration(mass);
            const double span = h1 - L.terminal_height_m;
            const double v2 = vz1 * vz1 - L.terminal_speed_m_s * L.terminal_speed_m_s;
            const double a_req = span > 0.0 ? v2 / (2.0 * span) : 1e9;
            if (a_req >= a_d) {
                go(FlightPhase::LandingBurn,
                   fmt("required deceleration %.3f m/s^2 >= design %.3f m/s^2 (ignition)", a_req, a_d), out);
                // The horizontal command starts from zero (upright) and slews from there
                // (engine kept lit: it carries on from the coast steering).
                if (!cfg_.keep_engine_lit) {
                    last_ax_ = last_ay_ = 0.0;
                    last_cmd_t_ = t;
                }
            }
        }
        if (phase_ == FlightPhase::LandingBurn && h <= L.terminal_height_m) {
            go(FlightPhase::TerminalDescent,
               fmt("foot height %.3f m <= terminal height %.3f m", h, L.terminal_height_m), out);
        }
    }
    if (L.enabled && in.leg_contact &&
        (phase_ == FlightPhase::LandingBurn || phase_ == FlightPhase::TerminalDescent ||
         phase_ == FlightPhase::Descent)) {
        go(FlightPhase::Landed,
           fmt("leg touchdown switches closed, estimated foot height %.3f m, vertical speed %.3f m/s (cutoff)",
               foot_height(in.r_L.z, in.usable_propellant_kg), in.v_L.z),
           out);
    }
    if (L.enabled && (in.leg_switch_failed || in.arrested_backup) && phase_ == FlightPhase::TerminalDescent) {
        const double hf = foot_height(in.r_L.z, in.usable_propellant_kg);
        arrested_s_ = (hf < 0.5 && std::abs(in.v_L.z) < 0.25) ? arrested_s_ + (in.t_s - last_step_t_) : 0.0;
        if (arrested_s_ >= 0.1 - 1e-9) {
            out.landed_switches_open = !in.leg_switch_failed;
            go(FlightPhase::Landed,
               fmt(in.leg_switch_failed
                       ? "descent arrested (leg switches failed): estimated foot height %.3f m, vertical speed %.3f "
                         "m/s for %.2f s (cutoff)"
                       : "descent arrested with the leg switches open: estimated foot height %.3f m, vertical "
                         "speed %.3f m/s for %.2f s (cutoff)",
                   hf, in.v_L.z, arrested_s_),
               out);
        }
    }
    last_step_t_ = in.t_s;

    // ---- Outputs of the current phase.
    out.phase = phase_;
    const bool engine_on = phase_ == FlightPhase::Ignition || phase_ == FlightPhase::VerticalRise ||
                           phase_ == FlightPhase::PitchOver || phase_ == FlightPhase::PoweredAscent ||
                           phase_ == FlightPhase::LandingBurn || phase_ == FlightPhase::TerminalDescent;
    out.throttle = engine_on ? cfg_.throttle : 0.0;
    if (cfg_.keep_engine_lit && (phase_ == FlightPhase::Coast || phase_ == FlightPhase::Descent)) {
        out.throttle = cfg_.throttle_min;  // P8-02: never shut down in flight
    }
    out.attitude_control = phase_ == FlightPhase::VerticalRise || phase_ == FlightPhase::PitchOver ||
                           phase_ == FlightPhase::PoweredAscent || phase_ == FlightPhase::Coast ||
                           phase_ == FlightPhase::Descent || phase_ == FlightPhase::LandingBurn ||
                           phase_ == FlightPhase::TerminalDescent;
    const double phi = tilt_reference(t);
    const core::Vec3 axis{-std::sin(cfg_.pitch_azimuth_rad), std::cos(cfg_.pitch_azimuth_rad), 0.0};
    out.q_LB_ref = core::from_axis_angle(axis, phi) * fsw_upright_attitude();
    if (phase_ == FlightPhase::PitchOver && phi < cfg_.pitch_angle_rad) {
        out.w_B_ref = cfg_.pitch_rate_rad_s * core::inverse_rotate(out.q_LB_ref, axis);
    }
    // Engine kept lit (P8-02): steered toward the site through the coast and the fall.
    const bool lit_coast_now = cfg_.keep_engine_lit && cfg_.landing.enabled &&
                               (phase_ == FlightPhase::Coast || phase_ == FlightPhase::Descent);
    if ((phase_ == FlightPhase::LandingBurn || phase_ == FlightPhase::TerminalDescent || lit_coast_now) && in.valid) {
        landing_command(in, out);
    }
    return out;
}

double HopGuidance::design_deceleration_unfloored(double mass_kg) const {
    const auto& m = cfg_.model;
    const double thrust = cfg_.landing.design_throttle * m.mass_flow_max_kg_s * m.isp_vacuum_s * kG0 -
                          atm_.at(0.0).pressure_pa * m.nozzle_exit_area_m2;
    return thrust / mass_kg - m.gravity_m_s2;
}

double HopGuidance::design_deceleration(double mass_kg) const {
    // Floored at 0.2 m/s^2: the profile v_ref = -sqrt(v_f^2 + 2 a_d (h - h_f)) needs
    // a_d > 0 (a NaN reference once turned into an 85 deg tilt command, Phase 8c).
    return std::max(0.2, design_deceleration_unfloored(mass_kg));
}

void HopGuidance::note_limit(bool active, bool& flag, const char* what, const std::string& detail,
                             GuidanceOutput& out) {
    if (active && !flag) {
        out.events.push_back(std::string("guidance_limit: ") + what + " in use: " + detail);
    } else if (!active && flag) {
        out.events.push_back(std::string("guidance_limit_cleared: ") + what);
    }
    flag = active;
}

double HopGuidance::foot_height(double z, double usable_propellant_kg) const {
    return z - (cfg_.table.at(usable_propellant_kg).x_cm_m - cfg_.landing.foot_x_m);
}

double HopGuidance::start_lead_time() const {
    // Ignition delay, then the slew-limited ramp from 0 to the design throttle; with the
    // engine kept lit, only the ramp from the minimum throttle.
    if (cfg_.keep_engine_lit) {
        return (cfg_.landing.design_throttle - cfg_.throttle_min) / cfg_.model.throttle_slew_rate_per_s;
    }
    return cfg_.landing.ignition_delay_s + cfg_.landing.design_throttle / cfg_.model.throttle_slew_rate_per_s;
}

double HopGuidance::min_thrust_accel(double mass_kg) const {
    const auto& m = cfg_.model;
    return (cfg_.throttle_min * m.mass_flow_max_kg_s * m.isp_vacuum_s * kG0 -
            atm_.at(0.0).pressure_pa * m.nozzle_exit_area_m2) / mass_kg;
}

void HopGuidance::landing_command(const GuidanceInput& in, GuidanceOutput& out) {
    using interfaces::FlightPhase;
    const LandingConfig& L = cfg_.landing;
    const auto& m = cfg_.model;
    const double g = m.gravity_m_s2;
    const double mass = cfg_.table.at(in.usable_propellant_kg).mass_kg;
    const double a_d = design_deceleration(mass);
    {
        const double raw = design_deceleration_unfloored(mass);
        note_limit(!(raw >= 0.2), decel_floor_active_, "design-deceleration floor (0.2 m/s^2)",
                   fmt("the engine model gives %.3f m/s^2", raw), out);
    }
    const double h = foot_height(in.r_L.z, in.usable_propellant_kg);
    const bool terminal = phase_ == FlightPhase::TerminalDescent;
    // P8-02: engine kept lit through the coast and fall: the throttle stays at its
    // minimum and only the thrust direction is steered (toward the site).
    const bool lit_coast =
        cfg_.keep_engine_lit && (phase_ == FlightPhase::Coast || phase_ == FlightPhase::Descent);

    // Vertical channel. The integral removes a steady error in the flight software's
    // thrust model (an engine a few percent weaker or stronger than its design data).
    const double dt_cmd = last_cmd_t_ >= 0.0 ? std::max(0.0, in.t_s - last_cmd_t_) : 0.0;
    double a_z = 0.0;
    double v_err = 0.0;
    if (lit_coast) {
        a_z = min_thrust_accel(mass) - g;
    } else if (terminal) {
        v_err = -L.terminal_speed_m_s - in.v_L.z;
        a_z = L.vertical_gain_per_s * v_err;
    } else {
        const double span = std::max(0.0, h - L.terminal_height_m);
        const double v_ref = -std::sqrt(L.terminal_speed_m_s * L.terminal_speed_m_s + 2.0 * a_d * span);
        // Feed-forward, tapered over the last s_t metres before the gate: the throttle
        // needs t_r = (eta_d - eta_min) / slew to come down to hover, and over that
        // time the profile would otherwise overshoot the terminal speed (P7-06).
        const double t_r = (L.design_throttle - L.throttle_min) / m.throttle_slew_rate_per_s;
        const double s_t = 0.5 * a_d * t_r * t_r + L.terminal_speed_m_s * t_r;
        const double taper = std::clamp(span / s_t, 0.0, 1.0);
        const double ff = taper * a_d * std::clamp(in.v_L.z / v_ref, 0.0, 2.0);
        v_err = v_ref - in.v_L.z;
        a_z = ff + L.vertical_gain_per_s * v_err;
    }

    // Integrate only while the throttle is not saturated (anti-windup) and after the
    // engine's start lead time (before that the thrust is still coming up).
    if (!lit_coast) {
        if (burn_start_t_ < 0.0) {
            burn_start_t_ = in.t_s;
        }
        if (!throttle_saturated_ && in.t_s - burn_start_t_ >= start_lead_time()) {
            vz_integral_ = std::clamp(vz_integral_ + L.vertical_integral_per_s2 * v_err * dt_cmd,
                                      -L.vertical_integral_limit_m_s2, L.vertical_integral_limit_m_s2);
        }
        a_z += vz_integral_;
    }

    // Horizontal channel: to the site with zero horizontal velocity. A PD law whose
    // bandwidth (0.5 rad/s) sits an order of magnitude below the attitude loop's
    // (about 6 rad/s), so the attitude loop can be treated as a fast actuator (P7-06).
    const double ex = in.r_L.x - L.site_x_m;
    const double ey = in.r_L.y - L.site_y_m;
    // In the terminal phase the loop runs at half the bandwidth (K_p x 1/4, K_d x 1/2,
    // same damping): near hover thrust, with navigation in the loop, the full gains
    // drove a growing 4 rad/s attitude oscillation through the gimbal's sideways push
    // (P8-03).
    const bool climbing_lit = lit_coast && phase_ == FlightPhase::Coast;
    const double sc = (terminal || climbing_lit) ? L.terminal_bandwidth_scale : 1.0;
    double ax = -L.hold_kp_per_s2 * sc * sc * ex - L.hold_kd_per_s * sc * in.v_L.x;
    double ay = -L.hold_kp_per_s2 * sc * sc * ey - L.hold_kd_per_s * sc * in.v_L.y;
    const double f_z = std::max(0.1 * g, a_z + g);  // never command thrust downward
    // Climbing with the engine kept lit: a gentle loop (half bandwidth, 8 deg) that only
    // has to hold off the wind drift; the full loop overshot at minimum thrust (P8-02).
    const double tilt_max =
        terminal ? L.terminal_max_tilt_rad : (climbing_lit ? L.coast_max_tilt_rad : L.max_tilt_rad);
    const double a_h_max = f_z * std::tan(tilt_max);
    const double a_h = std::hypot(ax, ay);
    if (a_h > a_h_max) {
        ax *= a_h_max / a_h;
        ay *= a_h_max / a_h;
    }
    // Slew the horizontal command so the reference tilt moves at most tilt_slew_rad_s
    // (a 30 deg reversal takes 2 s: the attitude loop follows without saturating).
    if (last_cmd_t_ >= 0.0) {
        const double dt = std::max(0.0, in.t_s - last_cmd_t_);
        const double max_step = f_z * std::tan(L.tilt_slew_rad_s * dt);
        const double dx = ax - last_ax_;
        const double dy = ay - last_ay_;
        const double step = std::hypot(dx, dy);
        if (step > max_step) {
            ax = last_ax_ + dx * max_step / step;
            ay = last_ay_ + dy * max_step / step;
        }
    }
    // The slew limit works on the previous command; if the vertical thrust has just
    // dropped, that command can exceed the tilt limit: re-apply it (Phase 8c finding).
    const double a_h_slewed = std::hypot(ax, ay);
    if (a_h_slewed > a_h_max) {
        ax *= a_h_max / a_h_slewed;
        ay *= a_h_max / a_h_slewed;
    }
    last_ax_ = ax;
    last_ay_ = ay;
    last_cmd_t_ = in.t_s;
    out.accel_cmd_L = {ax, ay, f_z - g};

    // Thrust magnitude -> throttle (the flight software's engine model, ground pressure).
    const core::Vec3 f{ax, ay, f_z};
    const double fn = core::norm(f);
    const double p_amb = atm_.at(std::max(0.0, in.r_L.z)).pressure_pa;
    double thrust_accel = fn;
    if (lit_coast) {
        // The vertical thrust stays at the minimum-throttle value (what the apogee
        // predictor assumes). The throttle is raised by 1/cos of the ESTIMATED tilt of
        // the body axis, not of the commanded one: after the ascent cutoff the vehicle
        // takes a few seconds to turn to the new reference, and sizing the throttle on
        // the reference left the vertical thrust up to 2.2 % short (condition C2.6).
        // The cosine is floored at the 15 deg landing tilt limit.
        const double c_est = core::rotate(in.q_LB, core::Vec3{1.0, 0.0, 0.0}).z;
        const double c = std::max(c_est, std::cos(L.max_tilt_rad));
        note_limit(c_est < c, cos_floor_active_, "lit-coast cosine floor (P8-05)",
                   fmt("estimated tilt %.1f deg beyond %.1f deg", std::acos(std::clamp(c_est, -1.0, 1.0)) * 57.29577951308232,
                       L.max_tilt_rad * 57.29577951308232),
                   out);
        thrust_accel = std::max(fn, f_z / c);
    }
    const double eta =
        (mass * thrust_accel + p_amb * m.nozzle_exit_area_m2) / (m.mass_flow_max_kg_s * m.isp_vacuum_s * kG0);
    out.throttle = std::clamp(eta, L.throttle_min, L.throttle_max);
    throttle_saturated_ = !lit_coast && out.throttle != eta;

    // Point body x along f: the smallest rotation from upright (no roll commanded).
    const core::Vec3 fhat = (1.0 / fn) * f;
    const core::Vec3 axis{-fhat.y, fhat.x, 0.0};  // e_z x fhat
    const double s = core::norm(axis);
    const double tilt = std::atan2(s, fhat.z);
    out.q_LB_ref = (s > 1e-12 ? core::from_axis_angle((1.0 / s) * axis, tilt) : core::Quaternion{}) *
                   fsw_upright_attitude();
    out.w_B_ref = {};
}

}  // namespace vtvl::fsw
