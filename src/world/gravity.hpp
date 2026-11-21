// gravity.hpp - gravitational acceleration in the flat local frame L (model M-1).
//
// Decision D2(b): flat, non-rotating Earth. Gravity points along -z_L and its
// magnitude falls with altitude by the inverse-square law
//     g(z) = g0 * (r0 / (r0 + z))^2
// with r0 = 6 356 766 m, the effective Earth radius used by the U.S. Standard
// Atmosphere 1976 (baseline reference R-03), so gravity and the Phase 3
// atmosphere use the same model. Horizontal variation of the gravity direction
// (Earth curvature) is ignored; that error is bounded in the Phase 4 notes.
// "constant" and "none" exist for verification cases with exact solutions.
#pragma once

#include "core/constants.hpp"
#include "core/vec3.hpp"

namespace vtvl::world {

enum class GravityModel { None, Constant, InverseSquare };

struct GravityParams {
    GravityModel model{GravityModel::InverseSquare};
    double g0_m_s2{core::kStandardGravity};  // surface value [m/s^2] (USSA-1976 uses standard gravity)
    double earth_radius_m{0.0};              // set from the scenario file; 0 is rejected on load
};

[[nodiscard]] inline core::Vec3 gravity_L(const GravityParams& p, const core::Vec3& r_L) {
    switch (p.model) {
        case GravityModel::None:
            return {0.0, 0.0, 0.0};
        case GravityModel::Constant:
            return {0.0, 0.0, -p.g0_m_s2};
        case GravityModel::InverseSquare: {
            const double ratio = p.earth_radius_m / (p.earth_radius_m + r_L.z);
            return {0.0, 0.0, -p.g0_m_s2 * ratio * ratio};
        }
    }
    return {0.0, 0.0, 0.0};  // unreachable; keeps compilers quiet
}

}  // namespace vtvl::world
