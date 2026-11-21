// aero.hpp - aerodynamic drag for the 3-DOF model (model M-6, drag part; DYN-05 partial).
//
//     F_D = -1/2 rho |v_rel| v_rel C_D(M) S_ref,   v_rel = v - wind,   M = |v_rel| / a
//
// C_D(M) is a table, interpolated linearly in Mach and held constant beyond its
// ends. In 3-DOF there is no attitude, so one axial-flow C_D is used whichever way
// the vehicle moves; lift, normal force and moments arrive with 6-DOF (Phase 4).
//
// DATA STATUS: the VTVL-H1 table in config/vehicles/h1.toml is a labelled
// PLACEHOLDER (research gap: no sourced coefficients for this shape). Results
// that depend on drag inherit that limitation.
#pragma once

#include <cstddef>
#include <vector>

#include "core/vec3.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::world {

struct DragParams {
    double reference_area_m2{0.0};
    std::vector<double> mach;  // strictly increasing
    std::vector<double> cd;    // same length as mach
};

[[nodiscard]] inline double drag_coefficient(const DragParams& d, double mach) {
    if (d.mach.empty()) {
        return 0.0;
    }
    if (mach <= d.mach.front()) {
        return d.cd.front();
    }
    if (mach >= d.mach.back()) {
        return d.cd.back();
    }
    std::size_t i = 1;
    while (d.mach[i] < mach) {
        ++i;
    }
    const double f = (mach - d.mach[i - 1]) / (d.mach[i] - d.mach[i - 1]);
    return d.cd[i - 1] + f * (d.cd[i] - d.cd[i - 1]);
}

struct DragResult {
    core::Vec3 force_L{};
    double mach{0.0};
    double dynamic_pressure_pa{0.0};
};

[[nodiscard]] inline DragResult drag(const DragParams& d, const AtmosphereState& atm, const core::Vec3& v_rel_L) {
    DragResult r;
    const double speed = core::norm(v_rel_L);
    if (speed == 0.0 || atm.density_kg_m3 == 0.0) {
        return r;
    }
    r.mach = (atm.speed_of_sound_m_s > 0.0) ? speed / atm.speed_of_sound_m_s : 0.0;
    r.dynamic_pressure_pa = 0.5 * atm.density_kg_m3 * speed * speed;
    const double cd = drag_coefficient(d, r.mach);
    r.force_L = (-r.dynamic_pressure_pa * cd * d.reference_area_m2 / speed) * v_rel_L;
    return r;
}

}  // namespace vtvl::world
