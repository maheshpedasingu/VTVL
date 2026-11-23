// frames.hpp - Earth frames for the orbital module (Phase 12; decision E5, ORB-V5).
//
// ECI: Earth-centred inertial, J2000 axes. ECEF: Earth-centred, Earth-fixed. The rotation
// between them is taken as a uniform rotation about z by the Earth rotation angle
//   theta(t) = theta_0 + omega_E t
// (precession, nutation and polar motion neglected: a stated simplification, of order
// 1e-4 rad per decade for precession, to be replaced if a phase needs it).
//   r_ecef = R3(theta) r_eci,  v_ecef = R3(theta) v_eci - omega_E z x r_ecef
// Geodetic latitude, longitude and height on the WGS 84 ellipsoid: closed-form direct
// conversion, and the inverse by fixed-point iteration on the latitude to 1e-14 rad.
#pragma once

#include "core/vec3.hpp"
#include "orbit/elements.hpp"

namespace vtvl::orbit {

struct Geodetic {
    double lat{0.0};  // geodetic latitude [rad]
    double lon{0.0};  // longitude, east positive [rad]
    double h{0.0};    // height above the ellipsoid [m]
};

[[nodiscard]] State eci_to_ecef(const State& eci, double theta);
[[nodiscard]] State ecef_to_eci(const State& ecef, double theta);
[[nodiscard]] core::Vec3 geodetic_to_ecef(const Geodetic& g);
[[nodiscard]] Geodetic ecef_to_geodetic(const core::Vec3& r);

}  // namespace vtvl::orbit
