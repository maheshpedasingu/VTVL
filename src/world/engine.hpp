// engine.hpp - engine model (model M-4; PRP-01 to PRP-04, PRP-08).
//
// Fidelity: QUASI-STEADY with first-order throttle dynamics and a start/stop
// sequence. No combustion or turbopump dynamics.
//
//   Actual throttle eta (a state, integrated with the vehicle):
//     instant:      eta = commanded target at the start of each tick (verification)
//     first_order:  d eta/dt = clamp((eta_target - eta) / tau, -slew, +slew)
//   Mass flow and thrust come from the SAME eta (they cannot disagree):
//     mdot = eta * mdot_max
//     T    = max(0, mdot * c_vac - p_a * A_e),   c_vac = Isp_vac * g0
//   The max(0, .) matters only during start-up and tail-off at low throttle near
//   sea level, where a real over-expanded nozzle would separate. Negative thrust
//   is unphysical and is clamped; flow separation itself is NOT modelled.
//
//   Start/stop sequence (first_order only), decided at tick boundaries:
//     Off --cmd>0--> Starting --after ignition_delay--> Running (target = cmd)
//     Running --cmd=0--> ShuttingDown (target 0) --eta <= shutdown_complete--> Off
//     Starting --cmd=0--> Off (start aborted before ignition)
//     any --propellant exhausted--> Off, eta = 0 (flameout)
#pragma once

#include <algorithm>
#include <cstdint>

#include "core/constants.hpp"

namespace vtvl::world {

struct EngineParams {
    double isp_vacuum_s{0.0};
    double mass_flow_max_kg_s{0.0};
    double throttle_min{0.0};
    double throttle_max{1.0};
    double nozzle_exit_area_m2{0.0};
    double throttle_time_constant_s{0.0};    // tau
    double throttle_slew_rate_per_s{0.0};    // max |d eta/dt|
    double ignition_delay_s{0.0};            // start command -> ignition
    double shutdown_complete_throttle{0.0};  // eta below which tail-off counts as finished
    // Geometry (Phase 4). Structural frame S: origin at the gimbal pivot.
    double nozzle_exit_x_m{0.0};    // exit-plane centre along the nozzle axis (negative: below the pivot)
    double gimbal_limit_rad{0.0};   // |deflection| limit about each gimbal axis
    // Gimbal actuator (Phase 6, M-8): first-order lag with a rate limit.
    double gimbal_rate_limit_rad_s{0.0};
    double gimbal_time_constant_s{0.0};
};

enum class EngineDynamics { Instant, FirstOrder };

enum class EngineMode : int { Off = 0, Starting = 1, Running = 2, ShuttingDown = 3, Failed = 4 };

struct EngineOutput {
    double mass_flow_kg_s{0.0};
    double thrust_n{0.0};
};

// Thrust and mass flow from the ACTUAL throttle and ambient pressure.
[[nodiscard]] inline EngineOutput engine_output(const EngineParams& p, double eta, double ambient_pressure_pa,
                                                bool propellant_available) {
    if (!propellant_available || eta <= 0.0) {
        return {};
    }
    const double mdot = eta * p.mass_flow_max_kg_s;
    const double thrust = mdot * p.isp_vacuum_s * core::kStandardGravity - ambient_pressure_pa * p.nozzle_exit_area_m2;
    return {mdot, std::max(0.0, thrust)};
}

// d eta / dt for the first-order model with slew limit.
[[nodiscard]] inline double throttle_rate(const EngineParams& p, double target, double eta) {
    const double raw = (target - eta) / p.throttle_time_constant_s;
    return std::clamp(raw, -p.throttle_slew_rate_per_s, p.throttle_slew_rate_per_s);
}

}  // namespace vtvl::world
