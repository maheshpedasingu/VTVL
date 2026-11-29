// tower.hpp - DC-1 increment 1: the catch tower, its two arms and capture contact
// (docs/specs/DC1_TOWER_CAPTURE.md, DC1-01 to DC1-04, DC1-12; approved 2026-11-29).
//
// Tower frame T (DC1-01): origin at the tower base, z up, x toward the catch side; constant gravity
// -g z; Earth rotation neglected inside T (documented; the capture lasts under a minute).
//
// Arms (DC1-02): arm i (i = 0 at +y, i = 1 at -y; s_0 = +1, s_1 = -1) is a capsule of radius r_a from
// its pivot P_i = (p_x, s_i p_y, h + z_i) to P_i + L d_i, d_i = (cos th_i, -s_i sin th_i, 0): th = 0 is
// parallel to x, th > 0 swings the tip toward y = 0 (closing). Each arm has
//   - its own closing-angle actuator (the Phase 6 law):   th' = clamp((th_cmd - th)/tau, -rate, rate),
//     with th held inside [th_min, th_max];
//   - its own vertical shock absorber: m_a z'' = -k z - c z' + F_z,arm - k_bump k (z + stroke)  (z < -stroke)
//     (z = 0 is the loaded-by-its-own-weight rest position; F_z,arm is the contact load on the arm);
//   - its own load cell: the magnitude of the contact force on it.
//
// Vehicles (DC1-03): a capture interface per vehicle: mass, length, diameter, centre of mass (from the
// base, along body +x), principal inertias, and two hardpoints. Hardpoint j is a capsule of radius r_h
// from the body surface outward: A_j = (x_j - x_cg) e_x + R e_r, B_j = A_j + l_j e_r, e_r = (0, cos az, sin az)
// (body axes). The body is a capsule of radius R along its axis from the base to the top (station 0 to L).
//
// Contact (DC1-04, the M-15 family of the landing legs), between each hardpoint and each arm, and between
// the body and each arm (a structural strike):
//   delta = r_1 + r_2 - |closest points|,  n from the arm toward the vehicle,  v_n = (v_vehicle - v_arm) . n
//   N = k_c delta + c_c min(1, delta / ramp) (-v_n),  N >= 0
//   F_t = -mu N u / sqrt(|u|^2 + v_eps^2),  u the tangential relative velocity
// The tower column is a box; the body inside it (by R) is a structural strike with the same normal law.
//
// Vehicle: a rigid body in T (r, v, q body->T, omega body, constant mass during the capture) with an
// input thrust (T frame) and torque (body frame). Aerodynamics are neglected at capture speeds
// (< 2 m/s; documented). Integration: RK4, fixed step (E4-A1), with work accumulators for the damping
// and friction losses (the energy check of DC1-12).
// Every value is an UNRESOLVED placeholder (config/tower/*.toml).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "core/quaternion.hpp"
#include "core/vec3.hpp"

namespace vtvl::tower {

using core::Quaternion;
using core::Vec3;

struct Arm {
    double pivot_x{2.0}, pivot_y{6.0};       // m
    double length{20.0}, radius{0.5};        // m
    double angle_min_deg{-20.0}, angle_max_deg{40.0};
    double rate_deg_s{6.0}, tau_s{0.3};
    double mass_kg{20000.0};                 // effective mass of the arm's vertical motion
    double spring_n_m{2.0e6}, damper_n_s_m{6.2e5};
    double stroke_m{1.5}, bump_factor{50.0};
    double rated_load_n{3.0e6};
};

struct ContactLaw {
    double stiffness_n_m{5.0e8};
    double damping_n_s_m{3.7e6};
    double ramp_m{0.01};
    double friction{0.3};
    double friction_velocity_m_s{0.05};
};

struct Tower {
    double carriage_height_m{100.0};          // arm pivots (and arm axes at z = 0) above the base
    double catch_x_m{12.0};                    // the catch axis is the vertical line (catch_x, 0)
    std::array<Arm, 2> arms{};
    ContactLaw contact{};
    std::array<double, 6> column{-10.0, 0.0, -10.0, 10.0, 0.0, 150.0};   // x0 x1 y0 y1 z0 z1
    double gravity{9.80665};
    void validate() const;
};

struct Hardpoint {
    double station_m{62.0};
    double azimuth_deg{0.0};
    double protrusion_m{1.2};
    double radius_m{0.4};
};

struct Interface {                             // capture interface of one vehicle (DC1-03)
    std::string name;
    double mass_kg{150000.0};
    double length_m{70.0};
    double diameter_m{9.0};
    double x_cg_m{25.0};
    double i_axial{1.0e6}, i_trans{1.0e7};     // kg m^2
    std::array<Hardpoint, 2> hardpoints{};
    void validate() const;
};

// State: vehicle r(3) v(3) q(4) w(3); per arm th, z, z'; work lost in damping (contact, arm) and friction.
using S = std::array<double, 22>;
enum Idx : std::size_t { RX = 0, VX = 3, QW = 6, WX = 10, TH0 = 13, Z0 = 14, ZD0 = 15, TH1 = 16, Z1 = 17, ZD1 = 18, EDAMP = 19, EFRIC = 20, EARM = 21 };

struct Inputs {
    std::array<double, 2> angle_cmd_rad{0.0, 0.0};
    Vec3 thrust_T{0.0, 0.0, 0.0};
    Vec3 torque_B{0.0, 0.0, 0.0};
};

struct Contact {                               // one pair
    bool active{false};
    double depth{0.0};
    double normal_n{0.0};
    Vec3 force_T{};                            // on the vehicle
    Vec3 point_T{};
};

struct Loads {
    std::array<std::array<Contact, 2>, 2> hp{};   // [arm][hardpoint]
    std::array<Contact, 2> body_arm{};             // structural: body against arm i
    Contact body_column{};                          // structural: body against the tower column
    std::array<double, 2> arm_load_n{0.0, 0.0};    // load cell (magnitude on each arm)
    std::array<double, 2> arm_force_z{0.0, 0.0};   // vertical contact force on each arm
    Vec3 force_T{};                                 // total contact force on the vehicle
    Vec3 moment_B{};                                // about the CoM, body axes
    double damp_power{0.0}, fric_power{0.0};        // dissipated by the contacts [W]
    bool strike{false};
};

// Geometry helpers (exposed for tests).
struct Segment {
    Vec3 a, b;
};
// Closest points between two segments; returns (s, t) parameters in [0, 1].
void closest_points(const Segment& p, const Segment& q, double& s, double& t);
[[nodiscard]] Segment arm_segment(const Tower& tw, int i, double theta, double z);
[[nodiscard]] Vec3 hardpoint_point(const Interface& v, int j, double f);   // body axes, f in [0, 1] from base to tip
// Arm closing angle at which arm i's axis passes at |y| = R + clearance + r_a over the catch axis.
[[nodiscard]] double gap_angle(const Tower& tw, int i, const Interface& v, double clearance_m);

// swing_rate: each arm's closing-angle rate [rad/s] (its actuator law, swing_rate()).
[[nodiscard]] Loads loads(const Tower& tw, const Interface& v, const S& s, const std::array<double, 2>& swing_rate);
[[nodiscard]] double swing_rate(const Tower& tw, const Inputs& in, const S& s, int i);
[[nodiscard]] S deriv(const Tower& tw, const Interface& v, const Inputs& in, const S& s);
[[nodiscard]] S rk4(const Tower& tw, const Interface& v, const Inputs& in, const S& s, double h);

// Mechanical energy: vehicle kinetic + potential (z of the CoM), arms' kinetic + spring (+ bump) +
// contact springs. Plus the accumulated losses, it is conserved by the model (DC1-12).
[[nodiscard]] double energy(const Tower& tw, const Interface& v, const S& s);

}  // namespace vtvl::tower
