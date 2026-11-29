// capture.hpp - DC-1 increment 2: relative sensing, the vehicle-specific approach guidance and the arm
// closing timing (docs/specs/DC1_TOWER_CAPTURE.md DC1-05 to DC1-08; approved 2026-11-29; terminal throttle
// decision DC1-D1). Every value is an UNRESOLVED placeholder (config/tower/*.toml).
//
// Sensing (DC1-06): the tower ranges the vehicle's reference point (the midpoint of its two hardpoint roots)
// and its velocity, in T, at rate_hz, with Gaussian noise and a constant bias; the vehicle's own navigation
// gives its attitude and body rates with Gaussian noise. Samples are held between updates. The position used
// is the complementary filter p_f <- p_f + v_meas dt + (dt / filter_tau)(p_meas - p_f - v_meas dt), started at the
// first sample (a bias passes straight through it). The guidance and
// the arm logic use ONLY these measurements; the arm load cells reach the vehicle as a message.
//
// Vehicle approach guidance (DC1-07), at the guidance rate, on the measured state:
//   reference point target: (catch_x, 0, z_seat + h) with h the height above the seat;
//   lateral:   on the measured reference point: v_h,ref = -(kp/kd) e_h limited to v_lat_max;  a_h = kd (v_h,ref - v_h) limited to a_lat_max
//              (kp = wn^2, kd = 2 zeta wn: the PD law -kp e - kd v when nothing saturates);
//   vertical:  toward a floor height: h_clear (the body base above the arms) until |e_h| < clear_corridor, then
//              h_align: v_ref = -min(v_max, sqrt(2 a_brake d), d / h_tau) with d = h - floor (d < 0: -d / h_tau);
//              at h_align (|h - h_align| < 0.2 m) with |e_y| < corridor, |e_x| < corridor_x (y: toward the arms,
//              x: along them) and |v_h| < corridor_v, the final descent at v_ref = -v_descent (the vehicle tells
//              the tower it is descending);
//              a_z = k_v (v_ref - v_z);
//   thrust:    F = m (a + g z_hat), its direction (the attitude target) tilted at most tilt_max from vertical,
//              its magnitude held inside [throttle_min, throttle_max] x max_thrust; first-order lag tau;
//              the thrust acts along the body axis (the attitude controller turns the body);
//   attitude:  PD torque toward the target direction (bandwidth att_wn, damping att_zeta), limited to
//              torque_max (lumps gimbal and RCS; DC1-05);
//   touchdown: once the tower reports hardpoint load on both arms, the engine goes to throttle_min;
//   cut-off:   when each arm carries more than support_fraction of half of (weight - thrust) for support_s
//              (the engine cannot go below throttle_min, so the arms cannot see the full weight before cut-off);
//   abort:     below abort_height above the seat and before contact, if |e_y| > abort_lateral, |e_x| >
//              abort_lateral_x or the tilt exceeds abort_tilt: full thrust straight up (the outcome "aborted").
// Arm timing (DC1-08), on the tower's measurements and the vehicle's "descending" message: once the vehicle is
// in its final descent, each arm is triggered when the predicted time for the hardpoints to reach the seat,
// (h_measured) / max(-vz_measured, 0.05), falls below the arm's closing time plus lead_s; arm i receives its
// command delay_s[i] after the trigger (late arm) or never (disabled) - failure scenarios, DC1-11.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "tower/tower.hpp"

namespace vtvl::tower {

struct Sensing {
    double rate_hz{20.0};
    double pos_sigma_m{0.05}, vel_sigma_m_s{0.02};
    Vec3 pos_bias_m{0.0, 0.0, 0.0};
    double att_sigma_deg{0.1}, rate_sigma_deg_s{0.05};
    double filter_tau_s{0.5};            // complementary position filter: p += v_meas dt + (dt/tau)(p_meas - p)
    std::uint64_t seed{20261129};
};

struct Approach {                        // vehicle-specific (DC1-07)
    double max_thrust_n{4.0e6};
    double throttle_min{0.30}, throttle_max{1.0};
    double thrust_tau_s{0.2};
    double torque_max_nm{8.0e6};
    double att_wn{2.0}, att_zeta{0.8};
    double guidance_hz{50.0};
    double lat_wn{0.6}, lat_zeta{1.0}, a_lat_max{1.5}, v_lat_max_m_s{1.5};
    double k_v{1.5};
    double h_clear_m{69.5};              // hold height until |e_h| < clear_corridor: the body base above the arms
    double clear_corridor_m{0.5};
    double h_align_m{6.0};               // hardpoints this high above the seat: the align hold
    double h_tau_s{1.0};                 // height-hold time constant
    double v_descent_m_s{0.5}, v_max_m_s{12.0}, a_brake_m_s2{1.5};
    double corridor_m{0.05};             // |e_y| (toward the arms) allowed to start the final descent
    double corridor_x_m{0.3};            // |e_x| (along the arms) allowed to start the final descent
    double corridor_v_m_s{0.05};         // lateral speed allowed to start the final descent
    double tilt_max_deg{5.0};
    double abort_height_m{4.0}, abort_lateral_m{0.09}, abort_lateral_x_m{0.4}, abort_tilt_deg{6.0};
    double support_fraction{0.8}, support_s{0.2};
};

struct ArmLogic {
    double open_deg{-20.0};
    double lead_s{2.0};
    double clearance_m{0.1};             // arm surface to body at the pre-catch gap (the gap angle)
    std::array<double, 2> delay_s{0.0, 0.0};
    std::array<bool, 2> enabled{true, true};
};

struct CaptureRun {
    std::string outcome;                 // "contact" | "aborted" | "no_contact" (criteria in increment 3)
    double t_end{0.0};
    S state_end{};
    double first_contact_s{-1.0};
    double lateral_error_at_contact_m{0.0}, vertical_speed_at_contact_m_s{0.0}, lateral_speed_at_contact_m_s{0.0};
    double tilt_at_contact_deg{0.0}, tilt_rate_at_contact_deg_s{0.0};
    double cutoff_s{-1.0}, abort_s{-1.0}, first_strike_s{-1.0};
    std::array<double, 2> arms_closed_s{-1.0, -1.0};
    std::array<double, 2> arm_command_s{-1.0, -1.0};
    std::array<double, 2> max_arm_load_n{0.0, 0.0};
    std::array<double, 2> min_arm_z_m{0.0, 0.0};
    double hover_margin{0.0};            // weight / (throttle_min x max thrust): > 1 means the vehicle can hover
    double meas_pos_err_rms_m{0.0};      // measured minus true reference position (the sensing check)
    double filt_pos_err_rms_m{0.0};      // filtered minus true (per axis)
    double max_abs_ey_closing_m{0.0};    // true |e_y| while any arm is commanded and before contact
    std::vector<std::array<double, 24>> trace;   // t, state[22], thrust magnitude (every 0.05 s)
};

// Fly the capture from a prescribed approach state (DC1-01: the vehicle at the gate; arms at open_deg).
[[nodiscard]] CaptureRun fly_capture(const Tower& tw, const Interface& v, const Approach& ap, const Sensing& se, const ArmLogic& arms,
                                     const S& s0, double duration_s, double dt_s);

// The reference point (midpoint of the two hardpoint roots) in T, and its height above the seat when the
// hardpoints rest on the arms at the carriage height.
[[nodiscard]] Vec3 reference_point(const Interface& v, const S& s);
[[nodiscard]] double seat_height(const Tower& tw, const Interface& v);

}  // namespace vtvl::tower
