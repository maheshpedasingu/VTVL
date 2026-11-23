// guidance.hpp - hop guidance: flight-phase state machine and apogee predictor
// (Phase 6c; requirements GDN-01, GDN-02; model M-14 in MATHEMATICAL_MODEL.md).
//
// State machine (GDN-01). Every transition is taken on a named guard and logged
// with the value that satisfied it:
//
//   PadHold      -> Ignition       t >= ignition_time and navigation valid
//   Ignition     -> VerticalRise   estimated vertical speed >= liftoff_speed
//   Ignition     -> Abort          no liftoff within liftoff_timeout of ignition
//   VerticalRise -> PitchOver      estimated altitude >= pitch_start_altitude
//   PitchOver    -> PoweredAscent  reference tilt has reached pitch_angle
//   VerticalRise, PitchOver, PoweredAscent -> Coast
//                                  predicted apogee >= target_apogee   (cutoff)
//                                  or usable propellant <= reserve     (cutoff)
//   Coast        -> Descent        estimated vertical speed < 0 (apogee passed)
//   Descent      -> LandingBurn    predicted required deceleration >= design value
//   LandingBurn  -> TerminalDescent  estimated foot height <= terminal height
//   LandingBurn, TerminalDescent -> Landed   leg touchdown switches closed (cutoff)
//   TerminalDescent -> Landed      (switches failed, Phase 8c) descent arrested near the ground
//
// Landing (Phase 7b, model M-16; enabled by GuidanceConfig::landing.enabled):
//   h = z - (x_cm - x_foot)                      estimated height of the feet
//   a_d = (eta_d mdot_max c - p0 A_e) / m - g     design deceleration (throttle eta_d)
//   v_ref(h) = -sqrt(v_f^2 + 2 a_d (h - h_f))      vertical profile (h > h_f)
//   Ignition: free-fall the estimate over the engine's start lead time t_L
//     (ignition delay + ramp to eta_d), then ignite when v'^2 / (2 (h' - h_f)) >= a_d.
//   Vertical:  a_z = a_d clamp(v_z / v_ref, 0, 2) + K_v (v_ref - v_z) + K_i int (v_ref - v_z) dt
//              (terminal: v_ref = -v_f, no feed-forward)
//              (feed-forward tapered to 0 over the last s_t metres before the gate)
//   Horizontal (to the site, zero velocity): a_h = -K_p (r - r_s) - K_d v,
//     K_p = 0.25 /s^2, K_d = 1.0 /s (0.5 rad/s, critically damped, P7-06),
//     (terminal phase: half the bandwidth, K_p/4, K_d/2),
//     |a_h| <= (a_z + g) tan(tilt_max)   (tilt_max smaller in the terminal phase),
//     and the commanded tilt changes at most tilt_slew per second.
//   Thrust: f = (a_h, a_z + g); throttle eta = (m |f| + p A_e) / (mdot_max c),
//     clamped to the engine's range; the reference attitude points body x along f
//     (smallest rotation from upright, so no roll is commanded).
// Pitch program (GDN-02): vertical until pitch_start_altitude, then the reference
// tilts from the vertical toward azimuth psi (from local x toward local y) at
// pitch_rate up to pitch_angle, and holds it:
//   q_ref = q(a, phi) (x) q_upright,   a = (-sin psi, cos psi, 0)   (local axis)
//   w_ref = phi_dot R(q_ref)^T a                                       (body axes)
//
// Apogee predictor: point-mass integration of "cut off now", in the local frame,
// with the flight software's own models (design data, never the truth state):
//   dr/dt = v
//   dv/dt = (T(eta, p) d - 1/2 rho |v| v S C_A(Mach)) / m - g(z) e_z
//   dm/dt = -eta mdot_max                          (until eta <= shutdown_complete)
//   d eta/dt = clamp(-eta / tau, -slew, +slew)     (the engine's tail-off law)
// (with keep_engine_lit the throttle settles at its minimum instead of 0, and the
// engine keeps burning) starting from the navigation estimate, eta = commanded throttle, d = estimated
// body x axis (held), m from the table at the gauge reading. RK4, 0.02 s steps
// while the engine is running down, 0.1 s afterwards; the apogee is located by
// linear interpolation of v_z between steps. Neglected: lift and normal force,
// attitude motion after cutoff, wind (none in the simulation yet).
#pragma once

#include <algorithm>
#include <numbers>
#include <string>
#include <vector>

#include "core/quaternion.hpp"
#include "core/vec3.hpp"
#include "fsw/std_atmosphere.hpp"
#include "fsw/vehicle_table.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

// Upright: body x along local up (z). Same convention as world::upright_attitude(),
// restated here because the flight software does not include world code.
[[nodiscard]] inline core::Quaternion fsw_upright_attitude() {
    return core::from_axis_angle(core::Vec3{0.0, 1.0, 0.0}, -std::numbers::pi / 2.0);
}

// What the flight software knows about the engine and the airframe (design data).
struct PredictorModel {
    double mass_flow_max_kg_s{0.0};
    double isp_vacuum_s{0.0};
    double nozzle_exit_area_m2{0.0};
    double throttle_time_constant_s{0.0};
    double throttle_slew_rate_per_s{0.0};
    double shutdown_complete_throttle{0.0};
    double reference_area_m2{0.0};
    std::vector<double> mach;  // C_A table
    std::vector<double> cd;
    double earth_radius_m{0.0};
    double gravity_m_s2{0.0};  // at z = 0
    double coast_step_s{0.1};
    double tailoff_step_s{0.02};
};

struct PredictorInput {
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Vec3 thrust_dir_L{1.0, 0.0, 0.0};
    double mass_kg{0.0};
    double eta{0.0};  // engine throttle at cutoff
    double eta_final{0.0};  // throttle the engine settles at (0: shut down; Phase 8a: minimum)
};

struct ApogeePrediction {
    double apogee_m{0.0};
    double time_to_apogee_s{0.0};
    int steps{0};
};

[[nodiscard]] ApogeePrediction predict_apogee(const PredictorInput& in, const PredictorModel& m,
                                              const StdAtmosphere& atm);

// Landing (Phase 7b). Values are mission/design parameters from the scenario.
struct LandingConfig {
    bool enabled{false};
    double site_x_m{0.0};
    double site_y_m{0.0};
    double design_throttle{0.7};       // eta_d: sets the design deceleration
    double terminal_height_m{3.0};     // h_f (feet above the ground)
    double terminal_speed_m_s{0.8};    // v_f
    double vertical_gain_per_s{1.5};   // K_v
    double vertical_integral_per_s2{0.4};  // K_i: removes a steady thrust error
    double vertical_integral_limit_m_s2{3.0};
    double max_tilt_rad{0.26};         // during the burn
    double terminal_max_tilt_rad{0.05};
    double coast_max_tilt_rad{0.14};   // 8 deg: climbing to apogee with the engine kept lit
    double tilt_slew_rad_s{0.26};      // reference tilt changes at most this fast (15 deg/s)
    double hold_kp_per_s2{0.25};       // horizontal PD (burn and terminal phase)
    double hold_kd_per_s{1.0};
    double terminal_bandwidth_scale{0.5};  // terminal phase: horizontal loop at half bandwidth
    double foot_x_m{0.0};              // design data: structural station of the feet
    double ignition_delay_s{0.0};      // design data (engine)
    double throttle_min{0.4};
    double throttle_max{1.0};
};

struct GuidanceConfig {
    double ignition_time_s{0.0};
    double throttle{1.0};
    double target_apogee_m{0.0};
    double pitch_start_altitude_m{0.0};
    double pitch_angle_rad{0.0};
    double pitch_rate_rad_s{0.0};
    double pitch_azimuth_rad{0.0};
    double liftoff_speed_m_s{0.5};
    double liftoff_timeout_s{0.0};
    double propellant_reserve_kg{0.0};
    // Run the full predictor only once the cheap vacuum estimate z + vz^2/(2g)
    // passes this fraction of the target (it costs about 0.1 ms per call).
    double predictor_gate_fraction{0.7};
    // Phase 8a (P8-02): instead of shutting the engine down at "cutoff", hold it at its
    // minimum throttle through the coast and the fall, so the gimbal keeps attitude
    // authority (a crosswind otherwise turns the uncontrolled vehicle over).
    bool keep_engine_lit{false};
    double throttle_min{0.4};  // design data
    PredictorModel model;
    VehicleTable table;
    LandingConfig landing;
};

struct GuidanceInput {
    double t_s{0.0};
    bool valid{false};  // navigation (or test-mode truth) available
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    double usable_propellant_kg{0.0};
    bool leg_contact{false};
    // Phase 8c: the leg switches were found implausible (closed high above the ground)
    // and are ignored; touchdown is then inferred from the arrested descent: below
    // 0.5 m (estimated feet height) in the terminal phase, |v_z| < 0.25 m/s for 0.1 s.
    bool leg_switch_failed{false};
    // Phase 9c (FM-06): with the fault monitor on, the same arrested-descent test also
    // backs up switches that never close (failed open), so the engine is cut off.
    bool arrested_backup{false};
};

struct GuidanceOutput {
    interfaces::FlightPhase phase{interfaces::FlightPhase::PadHold};
    double throttle{0.0};
    core::Quaternion q_LB_ref{};
    core::Vec3 w_B_ref{};
    bool attitude_control{false};
    double predicted_apogee_m{-1.0};  // < 0: not computed this cycle
    core::Vec3 accel_cmd_L{};         // landing: commanded acceleration (without gravity)
    std::vector<std::string> events;  // transitions taken this cycle, with their guards
    // Phase 9c (FM-06): this cycle landed on the arrested-descent backup while the leg
    // switches were open and not known to be failed.
    bool landed_switches_open{false};
};

[[nodiscard]] const char* phase_name(interfaces::FlightPhase p);

class HopGuidance {
public:
    explicit HopGuidance(GuidanceConfig cfg);

    [[nodiscard]] GuidanceOutput step(const GuidanceInput& in);

    [[nodiscard]] interfaces::FlightPhase phase() const { return phase_; }
    [[nodiscard]] const GuidanceConfig& config() const { return cfg_; }

    // Landing helpers (public for unit tests).
    [[nodiscard]] double design_deceleration(double mass_kg) const;
    // Before the 0.2 m/s^2 floor (FM-10 reports when the floor is in use).
    [[nodiscard]] double design_deceleration_unfloored(double mass_kg) const;
    [[nodiscard]] double foot_height(double z, double usable_propellant_kg) const;
    [[nodiscard]] double start_lead_time() const;
    [[nodiscard]] double min_thrust_accel(double mass_kg) const;  // minimum-throttle thrust / m

    // Fault response (Phase 8c): the engine delivers k times its design thrust per unit
    // of propellant (k from the fault monitor's thrust estimate). Scales the effective
    // exhaust velocity used everywhere guidance models the engine (predictor, design
    // deceleration, minimum thrust, throttle from thrust).
    // The landing profile is re-planned for the weaker engine: the design throttle rises
    // to keep the design deceleration (capped at 90 % of full throttle, which keeps a
    // margin for the feedback); without it the design deceleration of a 20 % weaker
    // engine is about zero and the profile meaningless.
    void set_thrust_scale(double k) {
        cfg_.model.isp_vacuum_s = isp_design_s_ * k;
        cfg_.landing.design_throttle = std::min(design_throttle_ / k, 0.9 * cfg_.landing.throttle_max);
    }
    [[nodiscard]] double thrust_scale() const { return cfg_.model.isp_vacuum_s / isp_design_s_; }

private:
    void go(interfaces::FlightPhase to, const std::string& guard, GuidanceOutput& out);
    void landing_command(const GuidanceInput& in, GuidanceOutput& out);
    [[nodiscard]] double tilt_reference(double t) const;

    GuidanceConfig cfg_;
    double isp_design_s_{0.0};
    double design_throttle_{0.0};
    StdAtmosphere atm_;
    interfaces::FlightPhase phase_{interfaces::FlightPhase::PadHold};
    double t_ignition_{0.0};
    double t_pitch_start_{0.0};
    bool nav_wait_logged_{false};
    double last_ax_{0.0}, last_ay_{0.0}, last_cmd_t_{-1.0};  // landing: slewed horizontal command
    double vz_integral_{0.0};  // landing: integral of the vertical speed error (as an acceleration)
    double burn_start_t_{-1.0};
    bool throttle_saturated_{false};
    double arrested_s_{0.0};   // Phase 8c: time the descent has been arrested near the ground
    // Phase 9c (FM-10): limits that hide a model error, reported when they start and stop
    // acting.
    bool decel_floor_active_{false};
    bool cos_floor_active_{false};
    void note_limit(bool active, bool& flag, const char* what, const std::string& detail, GuidanceOutput& out);
    double last_step_t_{0.0};
};

}  // namespace vtvl::fsw
