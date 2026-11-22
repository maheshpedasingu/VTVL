// attitude_control.hpp - attitude controller and actuator allocation (Phase 6b;
// requirements CTL-01, CTL-03, CTL-04; model M-13 in MATHEMATICAL_MODEL.md).
//
// Set-point interface (CTL-04). Guidance hands control an AttitudeSetpoint: the
// reference attitude q_ref (body -> local), the reference body rate, the throttle,
// and whether attitude control is engaged. Control never decides the trajectory;
// guidance never touches the actuators.
//
// Control law (CTL-01), in angular-ACCELERATION units so the gains do not change
// as the vehicle burns propellant:
//
//   q_e     = conj(q_ref) (x) q_hat              body attitude error
//   theta_e = 2 atan2(|vec q_e|, w_e) vec(q_e)/|vec q_e|   (rotation vector, w_e >= 0)
//   alpha   = -Kp theta_e - Kd (w_hat - w_ref)    per axis, Kp = wn^2, Kd = 2 zeta wn
//   M_cmd   = J_hat alpha                         J_hat from the vehicle table
//
// Large errors (Phase 7b, P7-07). Written as a rate loop,
//   alpha = Kd (w_c + w_ref - w_hat),   w_c = -(Kp/Kd) theta_e,
// which is the same law. When the error is large, |w_c| is limited (keeping its
// direction, pitch and yaw together) to sqrt(2 beta alpha_max |theta_e|): the rate
// from which the available angular acceleration alpha_max (beta of it) can still
// stop the vehicle at the reference. alpha_max = T_hat x_cm sin(gimbal limit) / J_t
// for pitch/yaw and M_rcs / J_roll for roll. Small errors are untouched (the
// linear margins of CTL-02 still apply); without it a 45 deg error saturates the
// gimbal and the vehicle overshoots into a growing oscillation.
//
// The gains come from the linearised single-axis model J theta'' = M (the margin
// analysis in python/scripts/control_margins.py adds the actuator lag, the
// computation and sampling delay and the aerodynamic moment, at five flight
// conditions, decision P6-07).
//
// Allocation (CTL-03).
//   Pitch and yaw: engine gimbal. With the convention of world/rigid_body.hpp,
//     M_y = -T x_cm sin(d_p),   M_z = -T x_cm sin(d_y) cos(d_p)
//   so sin(d_p) = -M_y / (T x_cm), sin(d_y) = -M_z / (T x_cm cos d_p).
//   Saturation priority: (1) the DIRECTION of the transverse moment is kept and its
//   size reduced (both axes scaled by the same factor) when either axis would pass
//   the gimbal limit; (2) the step from the last command is limited to one cycle of
//   the gimbal rate limit, again by one common factor, so the command always passes
//   the rate check (FSW-03) and keeps its direction.
//   T_hat = m_hat f_x: the measured axial specific force times the table mass,
//   low-pass filtered. With the engine commanded off, or below
//   min_thrust_for_gimbal_n, there is no authority and the gimbal is centred.
//   Roll: RCS on-off thrusters, pulse-width modulated within the cycle:
//     on_time = clamp(M_x / M_rcs * T_cycle, -T_cycle, T_cycle), and 0 when
//     |on_time| < the valve's minimum on-time (a dead band).
#pragma once

#include <utility>

#include "core/quaternion.hpp"
#include "core/vec3.hpp"
#include "fsw/vehicle_table.hpp"

namespace vtvl::fsw {

// Guidance -> control (CTL-04).
struct AttitudeSetpoint {
    core::Quaternion q_LB_ref{};  // reference attitude, body -> local
    core::Vec3 w_B_ref{};         // reference body rate [rad/s]
    double throttle{0.0};
    bool engaged{false};          // false: gimbal centred, RCS off
    // The engine may be producing thrust: commanded on, or still in its tail-off
    // after a cutoff (Phase 7b). Only then is the gimbal given authority.
    bool thrust_expected{false};
};

// What control needs from navigation (and the latest IMU sample).
struct AttitudeEstimate {
    core::Quaternion q_LB{};
    core::Vec3 w_B{};                     // body rate, bias-corrected [rad/s]
    double specific_force_x_m_s2{0.0};   // axial specific force, bias-corrected
    double usable_propellant_kg{0.0};
};

struct AttitudeControlConfig {
    double pitch_yaw_natural_freq_rad_s{0.0};
    double pitch_yaw_damping{0.0};
    double roll_natural_freq_rad_s{0.0};
    double roll_damping{0.0};
    double thrust_filter_time_constant_s{0.0};
    double min_thrust_for_gimbal_n{0.0};
    double period_s{0.0};                   // flight-software period
    double gimbal_limit_rad{0.0};
    double gimbal_step_per_cycle_rad{0.0};  // rate limit x period (slightly reduced)
    double rcs_roll_moment_n_m{0.0};        // full-on roll moment, 2 F arm
    double rcs_min_on_time_s{0.0};
    // Large errors (Phase 7b): the commanded rate toward the reference is limited to
    // what the actuator can stop, sqrt(2 beta alpha_max |e|), beta = braking_fraction.
    double braking_fraction{0.25};
    // Engine design data, for the tail-off window (filled by the loader).
    double throttle_slew_rate_per_s{0.0};
    double throttle_time_constant_s{0.0};
    VehicleTable table;
};

struct AllocationInput {
    core::Vec3 moment_cmd_B{};
    double thrust_n{0.0};
    double x_cm_m{0.0};
    double last_gimbal_pitch_rad{0.0};
    double last_gimbal_yaw_rad{0.0};
};

struct AllocationOutput {
    double gimbal_pitch_rad{0.0};
    double gimbal_yaw_rad{0.0};
    double rcs_roll_on_time_s{0.0};
    double magnitude_scale{1.0};  // < 1: the gimbal limit reduced the transverse moment
    double rate_scale{1.0};       // < 1: the rate limit reduced the step
    bool roll_saturated{false};
};

[[nodiscard]] AllocationOutput allocate(const AllocationInput& in, const AttitudeControlConfig& cfg);

// Body attitude error theta_e of q_hat relative to q_ref (rotation vector, rad).
[[nodiscard]] core::Vec3 attitude_error(const core::Quaternion& q_ref, const core::Quaternion& q_hat);

struct ControlTelemetry {
    core::Vec3 attitude_error_B{};
    core::Vec3 alpha_cmd_B{};
    core::Vec3 moment_cmd_B{};
    double thrust_estimate_n{0.0};
    AllocationOutput allocation{};
};

class AttitudeController {
public:
    explicit AttitudeController(AttitudeControlConfig cfg) : cfg_(std::move(cfg)) {}

    [[nodiscard]] AllocationOutput step(const AttitudeSetpoint& sp, const AttitudeEstimate& est);

    [[nodiscard]] const ControlTelemetry& telemetry() const { return tel_; }
    [[nodiscard]] const AttitudeControlConfig& config() const { return cfg_; }

private:
    AttitudeControlConfig cfg_;
    double thrust_filtered_n_{0.0};
    bool thrust_init_{false};
    double last_p_{0.0};
    double last_y_{0.0};
    ControlTelemetry tel_{};
    [[nodiscard]] static core::Vec3 limited_rate(const core::Vec3& wc, double e_norm, double alpha_max, double beta);
};

}  // namespace vtvl::fsw
