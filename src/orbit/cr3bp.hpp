// cr3bp.hpp - circular restricted three-body problem (Phase 12b; F2, ORB-V9).
//
// Rotating, non-dimensional Earth–Moon frame: unit length = Earth–Moon distance, unit time =
// 1/(mean motion), mass parameter mu = m_Moon/(m_Earth + m_Moon). Earth at (-mu, 0, 0), Moon at
// (1 - mu, 0, 0); the frame turns at unit rate about +z. With r1, r2 the distances to Earth and
// Moon and U = (x^2 + y^2)/2 + (1 - mu)/r1 + mu/r2:
//   x'' - 2 y' = dU/dx,  y'' + 2 x' = dU/dy,  z'' = dU/dz
// Jacobi constant (conserved): C = 2U - |v|^2.
// Lagrange points: L4, L5 at (1/2 - mu, +-sqrt(3)/2, 0) exactly; L1, L2, L3 on the x axis as
// roots of dU/dx = 0 by Newton's method from Hill-sphere starting values.
// A verification model (Jacobi constant) and for understanding free returns; the mission
// propagator uses the ephemeris Moon (G2 and later), not this model.
#pragma once

#include <array>

#include "orbit/dop853.hpp"

namespace vtvl::orbit::cr3bp {

// mu from GM_Moon = 4.9028e12 m^3/s^2 (Part 2, G2) and GM_Earth = 3.986004418e14 m^3/s^2.
// Provisional: to be replaced by the values in the ephemeris header once F3 is decided.
inline constexpr double kEarthMoonMu = 4.9028e12 / (3.986004418e14 + 4.9028e12);

using State6 = std::array<double, 6>;  // x, y, z, vx, vy, vz (non-dimensional, rotating)

[[nodiscard]] State6 derivative(double mu, const State6& s);
[[nodiscard]] double jacobi(double mu, const State6& s);

struct LagrangePoints {
    double l1{0.0}, l2{0.0}, l3{0.0};  // x coordinates
    double l45_x{0.0}, l45_y{0.0};     // L4 = (l45_x, +l45_y), L5 = (l45_x, -l45_y)
};

[[nodiscard]] LagrangePoints lagrange_points(double mu);

[[nodiscard]] IntegrationResult<6> propagate(double mu, const State6& s0, double t0, double t1,
                                             const IntegrationOptions& opt = {});

}  // namespace vtvl::orbit::cr3bp
