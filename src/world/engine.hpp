// engine.hpp - Phase 2 engine model (model M-4, vacuum form).
//
// Quasi-steady and ideal (PRP-08):
//     mdot = throttle * mdot_max          [kg/s]
//     T    = mdot * c_vac,  c_vac = Isp_vac * g0   [N]
// Thrust and propellant use come from the SAME mass flow, so they cannot
// disagree (directive section 5). Phase 2 limitations, all removed in Phase 3:
//   * no ambient-pressure term (-p_a * A_e): sea-level thrust is overestimated
//     by about 6 kN (~10 %) for VTVL-H1;
//   * throttle responds instantly (no lag, no slew limit);
//   * no start-up or shut-down transient.
#pragma once

#include "core/constants.hpp"

namespace vtvl::world {

struct EngineParams {
    double isp_vacuum_s{0.0};
    double mass_flow_max_kg_s{0.0};
    double throttle_min{0.0};
    double throttle_max{1.0};
};

struct EngineOutput {
    double mass_flow_kg_s{0.0};
    double thrust_n{0.0};
};

[[nodiscard]] inline EngineOutput engine_output(const EngineParams& p, double throttle, bool propellant_available) {
    if (!propellant_available || throttle <= 0.0) {
        return {};
    }
    const double mdot = throttle * p.mass_flow_max_kg_s;
    return {mdot, mdot * p.isp_vacuum_s * core::kStandardGravity};
}

}  // namespace vtvl::world
