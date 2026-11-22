// landing_gear.hpp - landing legs and ground contact (Phase 7a, model M-15).
//
// Ground: the plane z = 0 of the local frame (the pad surface, decision P7-01).
// Legs: `count` legs, feet on a circle of radius R about the body x axis at
// structural station x_foot, at angles theta_i = pi/4 + 2 pi i / count measured
// from body y toward body z (four legs: at 45, 135, 225, 315 deg, so pitch and yaw
// both tip over an edge between two legs). Relative to the CoM:
//   p_i = (x_foot - x_cm, R cos theta_i, R sin theta_i)          (body axes)
//   foot position  r_i = r + R_LB p_i,   velocity  v_i = v + R_LB (w x p_i)
//   compression    d_i = max(0, -r_i,z)    (the leg strokes vertically)
//
// Each leg is a spring-damper (a shock absorber) acting along the ground normal:
//   N_i = k d_i + c s(d_i) (-v_i,z) + k_stop k max(0, d_i - stroke),   N_i >= 0
//   s(d) = min(1, d / d_ramp)
// The ramp makes the force continuous at first contact (RK4 integrates a smooth
// right-hand side); the bump stop represents the leg reaching the end of its
// stroke ("bottoming out", reported as a failure). The foot cannot pull on the
// ground: N_i is clipped at 0.
// Friction at each foot (regularised Coulomb):
//   F_t,i = -mu N_i u_i / sqrt(|u_i|^2 + v_eps^2),  u_i = horizontal foot velocity
// Below v_eps it acts like a strong viscous damper, so a vehicle at rest is held
// without a stick/slip switch. v_eps is chosen so the stiffest friction mode
// (yaw, feet at radius R) stays well inside RK4's stability limit at 1 ms.
// Forces act at the feet; the moment about the CoM is sum p_i x (R_LB^T F_i).
// Leg masses are part of the vehicle (M-7); leg and foot dynamics are not modelled.
//
// Collision geometry (Phase 8, condition C4.1): besides the feet, the structure is
// a chain of coaxial frusta (engine/nozzle, body), each from station x_a, radius r_a
// to station x_b, radius r_b. With the body axis e = R_LB (1,0,0) in local axes, the
// lowest point of the rim circle at station x, radius r is
//   z = r_z + (R_LB (x - x_cm, 0, 0))_z - r sqrt(1 - e_z^2)
// which is linear in (x, r) along a frustum, so the lowest point of a frustum is on
// one of its two end circles. The ground touching any structure point (not a foot)
// is a crash. Nozzle gimbal deflection is ignored (6 deg moves the 0.8 m nozzle exit
// 0.08 m sideways). The geometry is a PLACEHOLDER for the hypothetical vehicle.
// All parameter values are PLACEHOLDERS for the hypothetical vehicle.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "core/quaternion.hpp"
#include "core/vec3.hpp"

namespace vtvl::world {

inline constexpr int kMaxLegs = 8;
inline constexpr int kMaxSegments = 4;

struct CollisionSegment {  // coaxial frustum, structural stations
    double x_a_m{0.0};
    double r_a_m{0.0};
    double x_b_m{0.0};
    double r_b_m{0.0};
};

struct LegParams {
    int count{0};  // 0: no legs (the ground is the plane the CoM must stay above)
    double footprint_radius_m{0.0};
    double foot_x_m{0.0};  // structural station of the feet
    double stroke_m{0.0};
    double stiffness_n_m{0.0};
    double damping_n_s_m{0.0};
    double damping_ramp_m{0.005};
    double friction_coefficient{0.0};
    double friction_velocity_m_s{0.2};
    double bump_stop_factor{100.0};
    std::array<CollisionSegment, kMaxSegments> structure{};  // collision frusta (C4.1)
    int structure_count{0};
};

[[nodiscard]] inline core::Vec3 foot_position_B(const LegParams& p, int i, double x_cm_m) {
    const double th = std::numbers::pi / 4.0 + 2.0 * std::numbers::pi * i / p.count;
    return {p.foot_x_m - x_cm_m, p.footprint_radius_m * std::cos(th), p.footprint_radius_m * std::sin(th)};
}

// Height of the lowest foot above the ground (negative: below it).
[[nodiscard]] inline double lowest_foot_z(const LegParams& p, const core::Vec3& r_L, const core::Quaternion& q_LB,
                                          double x_cm_m) {
    double low = 1e300;
    for (int i = 0; i < p.count; ++i) {
        low = std::min(low, r_L.z + core::rotate(q_LB, foot_position_B(p, i, x_cm_m)).z);
    }
    return low;
}

// Height of the lowest point of the structure (everything but the feet).
[[nodiscard]] inline double lowest_structure_z(const LegParams& p, const core::Vec3& r_L, const core::Quaternion& q_LB,
                                               double x_cm_m) {
    const core::Vec3 e = core::rotate(q_LB, core::Vec3{1.0, 0.0, 0.0});
    const double s = std::sqrt(std::max(0.0, 1.0 - e.z * e.z));
    double low = 1e300;
    for (int i = 0; i < p.structure_count; ++i) {
        const CollisionSegment& c = p.structure[static_cast<std::size_t>(i)];
        low = std::min({low, r_L.z + (c.x_a_m - x_cm_m) * e.z - c.r_a_m * s,
                        r_L.z + (c.x_b_m - x_cm_m) * e.z - c.r_b_m * s});
    }
    return low;
}

// Lowest point of the whole collision geometry: feet and structure.
[[nodiscard]] inline double lowest_point_z(const LegParams& p, const core::Vec3& r_L, const core::Quaternion& q_LB,
                                           double x_cm_m) {
    return std::min(lowest_foot_z(p, r_L, q_LB, x_cm_m), lowest_structure_z(p, r_L, q_LB, x_cm_m));
}

// Largest distance from the CoM (at x_cm_m) to any collision point.
[[nodiscard]] inline double geometry_reach(const LegParams& p, double x_cm_m) {
    double reach = std::hypot(p.foot_x_m - x_cm_m, p.footprint_radius_m);
    for (int i = 0; i < p.structure_count; ++i) {
        const CollisionSegment& c = p.structure[static_cast<std::size_t>(i)];
        reach = std::max({reach, std::hypot(c.x_a_m - x_cm_m, c.r_a_m), std::hypot(c.x_b_m - x_cm_m, c.r_b_m)});
    }
    return reach;
}

struct ContactReport {
    core::Vec3 force_B{};   // total contact force, body axes
    core::Vec3 moment_B{};  // about the CoM, body axes
    double normal_total_n{0.0};
    std::array<double, kMaxLegs> compression_m{};
    int legs_in_contact{0};
    bool bottomed{false};   // a leg is past its stroke
};

[[nodiscard]] inline ContactReport ground_contact(const LegParams& p, const core::Vec3& r_L, const core::Vec3& v_L,
                                                  const core::Quaternion& q_LB, const core::Vec3& w_B,
                                                  double x_cm_m) {
    ContactReport out;
    for (int i = 0; i < p.count; ++i) {
        const core::Vec3 pb = foot_position_B(p, i, x_cm_m);
        const core::Vec3 rf = r_L + core::rotate(q_LB, pb);
        const double d = -rf.z;
        if (d <= 0.0) {
            continue;
        }
        const core::Vec3 vf = v_L + core::rotate(q_LB, core::cross(w_B, pb));
        double n = p.stiffness_n_m * d + p.damping_n_s_m * std::min(1.0, d / p.damping_ramp_m) * (-vf.z);
        if (d > p.stroke_m) {
            n += p.bump_stop_factor * p.stiffness_n_m * (d - p.stroke_m);
            out.bottomed = true;
        }
        n = std::max(0.0, n);
        out.compression_m[static_cast<std::size_t>(i)] = d;
        ++out.legs_in_contact;
        const double eps2 = p.friction_velocity_m_s * p.friction_velocity_m_s;
        const double s = p.friction_coefficient * n / std::sqrt(vf.x * vf.x + vf.y * vf.y + eps2);
        const core::Vec3 f_L{-s * vf.x, -s * vf.y, n};
        const core::Vec3 f_B = core::inverse_rotate(q_LB, f_L);
        out.force_B = out.force_B + f_B;
        out.moment_B = out.moment_B + core::cross(pb, f_B);
        out.normal_total_n += n;
    }
    return out;
}

}  // namespace vtvl::world
