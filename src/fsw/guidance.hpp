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
//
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
// starting from the navigation estimate, eta = commanded throttle, d = estimated
// body x axis (held), m from the table at the gauge reading. RK4, 0.02 s steps
// while the engine is running down, 0.1 s afterwards; the apogee is located by
// linear interpolation of v_z between steps. Neglected: lift and normal force,
// attitude motion after cutoff, wind (none in the simulation yet).
#pragma once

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
};

struct ApogeePrediction {
    double apogee_m{0.0};
    double time_to_apogee_s{0.0};
    int steps{0};
};

[[nodiscard]] ApogeePrediction predict_apogee(const PredictorInput& in, const PredictorModel& m,
                                              const StdAtmosphere& atm);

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
    PredictorModel model;
    VehicleTable table;
};

struct GuidanceInput {
    double t_s{0.0};
    bool valid{false};  // navigation (or test-mode truth) available
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    double usable_propellant_kg{0.0};
};

struct GuidanceOutput {
    interfaces::FlightPhase phase{interfaces::FlightPhase::PadHold};
    double throttle{0.0};
    core::Quaternion q_LB_ref{};
    core::Vec3 w_B_ref{};
    bool attitude_control{false};
    double predicted_apogee_m{-1.0};  // < 0: not computed this cycle
    std::vector<std::string> events;  // transitions taken this cycle, with their guards
};

[[nodiscard]] const char* phase_name(interfaces::FlightPhase p);

class HopGuidance {
public:
    explicit HopGuidance(GuidanceConfig cfg);

    [[nodiscard]] GuidanceOutput step(const GuidanceInput& in);

    [[nodiscard]] interfaces::FlightPhase phase() const { return phase_; }
    [[nodiscard]] const GuidanceConfig& config() const { return cfg_; }

private:
    void go(interfaces::FlightPhase to, const std::string& guard, GuidanceOutput& out);
    [[nodiscard]] double tilt_reference(double t) const;

    GuidanceConfig cfg_;
    StdAtmosphere atm_;
    interfaces::FlightPhase phase_{interfaces::FlightPhase::PadHold};
    double t_ignition_{0.0};
    double t_pitch_start_{0.0};
    bool nav_wait_logged_{false};
};

}  // namespace vtvl::fsw
