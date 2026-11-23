// transfer.hpp - transfer design: Hohmann and Lambert (Phase 12b; ORB-03, ORB-V7, ORB-V8).
//
// Hohmann transfer between coplanar circular orbits of radii r1, r2 (impulsive, design only):
//   a_t = (r1 + r2)/2,  dv1 = sqrt(mu/r1) (sqrt(2 r2/(r1 + r2)) - 1),
//   dv2 = sqrt(mu/r2) (1 - sqrt(2 r1/(r1 + r2))),  t = pi sqrt(a_t^3 / mu)
// (signed: both negative for r2 < r1, meaning retrograde burns).
//
// Lambert's problem: the conic from r1 to r2 in time t. Universal-variable formulation with
// bisection on psi (Vallado, Fundamentals of Astrodynamics and Applications, Algorithm 58):
//   A = d sqrt(r1 r2 (1 + cos dnu)),  y(psi) = r1 + r2 + A (psi c3 - 1)/sqrt(c2),
//   t(psi) = ((y/c2)^(3/2) c3 + A sqrt(y)) / sqrt(mu),
//   f = 1 - y/r1, g = A sqrt(y/mu), gdot = 1 - y/r2,  v1 = (r2 - f r1)/g, v2 = (gdot r2 - r1)/g
// with d = +1 for the short way (dnu < 180 deg) and -1 for the long way. The direction of motion
// is chosen by `prograde` (motion with +z angular momentum). Zero-revolution solutions only:
// multi-revolution transfers are not solved here (flagged in ORB-V8). A transfer angle within
// 1e-8 rad of 0 or 180 deg is refused (the plane is undefined).
#pragma once

#include "orbit/elements.hpp"

namespace vtvl::orbit {

struct Hohmann {
    double dv1{0.0};
    double dv2{0.0};
    double time_s{0.0};
    double a_transfer{0.0};
};

[[nodiscard]] Hohmann hohmann(double r1, double r2, double mu);

struct LambertSolution {
    core::Vec3 v1{};
    core::Vec3 v2{};
    double psi{0.0};
    int iterations{0};
};

// Throws std::invalid_argument for a degenerate geometry or a non-positive time, and
// std::runtime_error if the bisection fails to converge.
[[nodiscard]] LambertSolution lambert(const core::Vec3& r1, const core::Vec3& r2, double tof, double mu,
                                      bool prograde = true);

}  // namespace vtvl::orbit
