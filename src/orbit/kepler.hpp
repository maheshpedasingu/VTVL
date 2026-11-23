// kepler.hpp - exact two-body propagation by universal variables (Phase 12, ORB-V1 reference).
//
// Vallado, Fundamentals of Astrodynamics and Applications, Algorithm 8 (KEPLER). With
// alpha = 2/r0 - v0^2/mu and Stumpff functions c2(psi), c3(psi), psi = chi^2 alpha, Newton
// iteration on the universal anomaly chi of
//   sqrt(mu) dt = chi^3 c3 + (r0.v0/sqrt(mu)) chi^2 c2 + r0 chi (1 - psi c3),
// then the Lagrange coefficients f, g, fdot, gdot give r = f r0 + g v0, v = fdot r0 + gdot v0.
// Elliptic, near-parabolic and hyperbolic orbits; an elliptic dt is first reduced modulo the
// period. Used as the exact reference for the numerical propagator, not in flight.
#pragma once

#include "orbit/elements.hpp"

namespace vtvl::orbit {

[[nodiscard]] double stumpff_c2(double psi);
[[nodiscard]] double stumpff_c3(double psi);

// Throws std::runtime_error if the iteration does not converge.
[[nodiscard]] State kepler_propagate(const State& s0, double dt, double mu);

}  // namespace vtvl::orbit
