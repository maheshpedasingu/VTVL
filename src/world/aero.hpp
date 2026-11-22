// aero.hpp - static aerodynamic force in body axes (model M-6; DYN-05).
//
// With v_B = (u, v, w) the air-relative velocity in body axes, |v_B| = V,
// q = 1/2 rho V^2 and alpha_t = angle between v_B and the body axis x_b:
//
//     F_B = -1/2 rho V S [ C_A(M) u x_b  +  C_Na (0, v, w) ]  -  1/2 rho C_dc A_p V_c (0, v, w)
//
//   axial force   |F_x| = q S C_A(M) |cos alpha_t|, opposing the axial motion;
//   normal force  |F_n| = q S C_Na sin alpha_t, opposing the cross-flow;
//   cross-flow drag (Phase 8a): the viscous drag of the cylinder seen side-on,
//                 1/2 rho V_c^2 C_dc A_p with V_c = V sin alpha_t the cross-flow speed
//                 and A_p = 2 R L the planform area (REFERENCE AREA of C_dc: the side
//                 projection of the body cylinder, outer radius R, length L; 12 m^2 for
//                 VTVL-H1; NOT the cross-section S of C_A and C_Na). The classical slender-body
//                 form: linear in alpha for small angles, dominated by the
//                 cross-flow term near 90 deg. Without it, a 5 m/s breeze on the
//                 upright vehicle pushed with 34 N; with it, about 200 N.
//
// For flight along the axis (nose first or tail first) this is exactly the
// Phase 3 drag, -1/2 rho V C_A S v. The force acts at the centre of pressure
// x_cp on the axis (structural frame S), so its moment about the CoM is
// (x_cp - x_cm) x_b x F_B.
//
// DATA STATUS: C_A(M), C_Na and x_cp for VTVL-H1 are labelled PLACEHOLDERS in
// config/vehicles/h1.toml (research gap: no sourced coefficients for this
// shape). A single C_Na and x_cp are used for every Mach number and for
// nose-first and tail-first flight; real vehicles differ in both. C_dc = 0.8 is a
// PROVISIONAL PLACEHOLDER too, not a validated coefficient (condition C1.1). Results
// that depend on aerodynamics inherit this limitation.
#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

#include "core/vec3.hpp"
#include "world/atmosphere.hpp"

namespace vtvl::world {

struct AeroParams {
    double reference_area_m2{0.0};
    std::vector<double> mach;  // strictly increasing
    std::vector<double> cd;    // axial coefficient C_A, same length as mach
    double normal_force_slope_per_rad{0.0};  // C_Na
    double center_of_pressure_x_m{0.0};      // x_cp, structural frame S
    double crossflow_drag_coefficient{0.0};  // C_dc (Phase 8a)
    double planform_area_m2{0.0};            // A_p = 2 R L
};

[[nodiscard]] inline double drag_coefficient(const AeroParams& d, double mach) {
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

struct AeroResult {
    core::Vec3 force_B{};
    double mach{0.0};
    double dynamic_pressure_pa{0.0};
    double alpha_total_rad{0.0};  // angle between the air-relative velocity and x_b, [0, pi]
};

[[nodiscard]] inline AeroResult aero_force(const AeroParams& d, const AtmosphereState& atm, const core::Vec3& v_rel_B) {
    AeroResult r;
    const double speed = core::norm(v_rel_B);
    if (speed == 0.0) {
        return r;
    }
    r.alpha_total_rad = std::atan2(std::hypot(v_rel_B.y, v_rel_B.z), v_rel_B.x);
    if (atm.density_kg_m3 == 0.0) {
        return r;
    }
    r.mach = (atm.speed_of_sound_m_s > 0.0) ? speed / atm.speed_of_sound_m_s : 0.0;
    r.dynamic_pressure_pa = 0.5 * atm.density_kg_m3 * speed * speed;
    const double k = -0.5 * atm.density_kg_m3 * speed * d.reference_area_m2;
    const double ca = drag_coefficient(d, r.mach);
    const double cn = d.normal_force_slope_per_rad;
    const double vc = std::hypot(v_rel_B.y, v_rel_B.z);
    const double kc = -0.5 * atm.density_kg_m3 * d.crossflow_drag_coefficient * d.planform_area_m2 * vc;
    r.force_B = {k * ca * v_rel_B.x, (k * cn + kc) * v_rel_B.y, (k * cn + kc) * v_rel_B.z};
    return r;
}

}  // namespace vtvl::world
