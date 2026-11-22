#include "fsw/attitude_control.hpp"

#include <algorithm>
#include <cmath>

namespace vtvl::fsw {

core::Vec3 attitude_error(const core::Quaternion& q_ref, const core::Quaternion& q_hat) {
    // to_rotation_vector takes the short way round (w >= 0), so the error angle is in [0, pi].
    return core::to_rotation_vector(core::conjugate(q_ref) * q_hat);
}

AllocationOutput allocate(const AllocationInput& in, const AttitudeControlConfig& cfg) {
    AllocationOutput out;

    // Roll: pulse width within one cycle, dead band below the minimum on-time.
    if (cfg.rcs_roll_moment_n_m > 0.0) {
        double on = in.moment_cmd_B.x / cfg.rcs_roll_moment_n_m * cfg.period_s;
        if (std::abs(on) > cfg.period_s) {
            out.roll_saturated = true;
            on = std::copysign(cfg.period_s, on);
        }
        out.rcs_roll_on_time_s = (std::abs(on) < cfg.rcs_min_on_time_s) ? 0.0 : on;
    }

    // Pitch and yaw: required sines of the gimbal angles.
    double sp = 0.0;
    double sy = 0.0;
    const double arm = in.thrust_n * in.x_cm_m;
    if (in.thrust_n >= cfg.min_thrust_for_gimbal_n && arm > 0.0) {
        sp = -in.moment_cmd_B.y / arm;
        sy = -in.moment_cmd_B.z / arm;
    }
    // (1) Magnitude: keep the direction, shrink both axes together.
    const double s_lim = std::sin(cfg.gimbal_limit_rad);
    const double biggest = std::max(std::abs(sp), std::abs(sy));
    if (biggest > s_lim) {
        out.magnitude_scale = s_lim / biggest;
        sp *= out.magnitude_scale;
        sy *= out.magnitude_scale;
    }
    const double dp_target = std::asin(sp);
    const double dy_target = std::asin(std::clamp(sy / std::cos(dp_target), -s_lim, s_lim));

    // (2) Rate: limit the step, again by one common factor.
    const double step_p = dp_target - in.last_gimbal_pitch_rad;
    const double step_y = dy_target - in.last_gimbal_yaw_rad;
    const double biggest_step = std::max(std::abs(step_p), std::abs(step_y));
    if (biggest_step > cfg.gimbal_step_per_cycle_rad) {
        out.rate_scale = cfg.gimbal_step_per_cycle_rad / biggest_step;
    }
    // asin(sin(limit)) can exceed the limit by an ulp: clamp, so the command always
    // passes the limit check (FSW-03).
    out.gimbal_pitch_rad = std::clamp(in.last_gimbal_pitch_rad + out.rate_scale * step_p, -cfg.gimbal_limit_rad,
                                      cfg.gimbal_limit_rad);
    out.gimbal_yaw_rad = std::clamp(in.last_gimbal_yaw_rad + out.rate_scale * step_y, -cfg.gimbal_limit_rad,
                                    cfg.gimbal_limit_rad);
    return out;
}

core::Vec3 AttitudeController::limited_rate(const core::Vec3& wc, double e_norm, double alpha_max, double beta) {
    const double lim = std::sqrt(2.0 * beta * std::max(0.0, alpha_max) * e_norm);
    const double n = core::norm(wc);
    return (n > lim && n > 0.0) ? (lim / n) * wc : wc;
}

AllocationOutput AttitudeController::step(const AttitudeSetpoint& sp, const AttitudeEstimate& est) {
    const VehicleTablePoint vp = cfg_.table.at(est.usable_propellant_kg);

    // Thrust estimate: mass times measured axial specific force, low-pass filtered.
    const double t_raw = std::max(0.0, vp.mass_kg * est.specific_force_x_m_s2);
    if (!thrust_init_) {
        thrust_filtered_n_ = t_raw;
        thrust_init_ = true;
    } else {
        const double a = cfg_.period_s / (cfg_.thrust_filter_time_constant_s + cfg_.period_s);
        thrust_filtered_n_ += a * (t_raw - thrust_filtered_n_);
    }

    tel_ = ControlTelemetry{};
    tel_.thrust_estimate_n = thrust_filtered_n_;
    AllocationInput in;
    // Only engine thrust gives gimbal authority. With the engine commanded off the
    // accelerometer still sees drag (falling tail-first it even points along +x_b),
    // which must not be mistaken for thrust.
    in.thrust_n = sp.thrust_expected ? thrust_filtered_n_ : 0.0;
    in.x_cm_m = vp.x_cm_m;
    in.last_gimbal_pitch_rad = last_p_;
    in.last_gimbal_yaw_rad = last_y_;
    if (sp.engaged) {
        const core::Vec3 e = attitude_error(sp.q_LB_ref, est.q_LB);
        const core::Vec3 de = est.w_B - sp.w_B_ref;
        const double wn = cfg_.pitch_yaw_natural_freq_rad_s;
        const double kp = wn * wn;
        const double kd = 2.0 * cfg_.pitch_yaw_damping * wn;
        const double wr = cfg_.roll_natural_freq_rad_s;
        const double kpr = wr * wr;
        const double kdr = 2.0 * cfg_.roll_damping * wr;
        // Rate loop with the large-error limit (pitch/yaw together, roll separately).
        const double beta = cfg_.braking_fraction;
        const double a_py = in.thrust_n * vp.x_cm_m * std::sin(cfg_.gimbal_limit_rad) / vp.j_transverse_kg_m2;
        const double a_r = cfg_.rcs_roll_moment_n_m / vp.j_roll_kg_m2;
        const core::Vec3 wc_py = limited_rate({0.0, -(kp / kd) * e.y, -(kp / kd) * e.z}, std::hypot(e.y, e.z), a_py,
                                              beta);
        const core::Vec3 wc_r = limited_rate({-(kpr / kdr) * e.x, 0.0, 0.0}, std::abs(e.x), a_r, beta);
        const core::Vec3 alpha{kdr * (wc_r.x - de.x), kd * (wc_py.y - de.y), kd * (wc_py.z - de.z)};
        tel_.attitude_error_B = e;
        tel_.alpha_cmd_B = alpha;
        tel_.moment_cmd_B = {vp.j_roll_kg_m2 * alpha.x, vp.j_transverse_kg_m2 * alpha.y,
                             vp.j_transverse_kg_m2 * alpha.z};
        in.moment_cmd_B = tel_.moment_cmd_B;
    }
    // Not engaged: zero moment -> the gimbal returns to centre at the rate limit, RCS off.
    const AllocationOutput out = allocate(in, cfg_);
    last_p_ = out.gimbal_pitch_rad;
    last_y_ = out.gimbal_yaw_rad;
    tel_.allocation = out;
    return out;
}

}  // namespace vtvl::fsw
