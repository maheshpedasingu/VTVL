// elements.hpp - classical orbital elements from a state and back (Phase 12, ORB-02).
//
// State (r, v) in an inertial frame centred on a body with gravitational parameter mu.
//   h = r x v, n = z x h (node vector), e_vec = ((v^2 - mu/r) r - (r.v) v) / mu
//   energy E = v^2/2 - mu/r, a = -mu / (2E) (negative for hyperbolas), p = h^2 / mu
//   i = acos(h_z / h), RAAN = atan2(n_y, n_x), omega and nu from e_vec, n and r
// Singular cases (Vallado, Fundamentals of Astrodynamics and Applications, Alg. 9), with the
// tolerance kSmall on e and on sin i:
//   circular inclined:   omega = 0, nu = argument of latitude u (from the node)
//   elliptic equatorial: RAAN = 0, omega = longitude of periapsis (from x)
//   circular equatorial: RAAN = omega = 0, nu = true longitude (from x)
// Retrograde equatorial orbits (i = 180 deg) use the same conventions with h_z < 0.
// Parabolic orbits (e = 1 within kSmall) are refused by elements_to_state.
#pragma once

#include "core/vec3.hpp"

namespace vtvl::orbit {

struct OrbitalElements {
    double a{0.0};     // semi-major axis [m] (negative: hyperbola)
    double e{0.0};     // eccentricity
    double i{0.0};     // inclination [rad]
    double raan{0.0};  // right ascension of the ascending node [rad]
    double argp{0.0};  // argument of periapsis [rad]
    double nu{0.0};    // true anomaly [rad]
};

struct OrbitSummary {
    OrbitalElements el;
    double energy{0.0};          // specific energy [J/kg]
    double h{0.0};               // specific angular momentum magnitude [m^2/s]
    double p{0.0};               // semi-latus rectum [m]
    double periapsis_m{0.0};     // radius
    double apoapsis_m{0.0};      // radius (infinity for e >= 1)
    double period_s{0.0};        // infinity for e >= 1
};

inline constexpr double kSmall = 1e-11;

[[nodiscard]] OrbitSummary state_to_elements(const core::Vec3& r, const core::Vec3& v, double mu);

struct State {
    core::Vec3 r{};
    core::Vec3 v{};
};

// Throws std::invalid_argument for parabolic or inconsistent elements (a and e of different
// kinds, or a true anomaly beyond a hyperbola's asymptote).
[[nodiscard]] State elements_to_state(const OrbitalElements& el, double mu);

}  // namespace vtvl::orbit
