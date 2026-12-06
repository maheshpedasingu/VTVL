// booster6dof.hpp - Phase RB increment RB-a: the booster as a rigid body (6-DoF) for the recovery
// study (docs/specs/RB_6DOF_BOOSTER_RECOVERY.md, RB-02, RB-03, RB-08; approved 2026-11-28).
//
// State X (15): r, v (ECI, m, m/s), q (body -> ECI, w x y z), omega (body, rad/s), m (kg), ideal dv.
// Body axes: +x along the vehicle axis from the engines toward the top; y, z transverse. Engines
// thrust along +x through the centre of mass (no gimbal in RB-a; RB-b adds it).
//
//   r'' = g_J2(r) + (F/m) d + A_aero/m          d = +x_B (Free) or the commanded u (Ideal)
//   q'  = 1/2 q (x) [0, omega]                   omega' = I^-1 (M - omega x I omega)
//   m'  = -F / (g0 Isp(p))                        (same throttle law as recovery.hpp, P19-09)
//
// Gravity (J2), atmosphere (USSA-1976 x density scale, wind) and the throttle law are written here
// again, independently of recovery.cpp, so that RB-08(a) compares two implementations.
//
// Aerodynamics (RB-03, all values UNRESOLVED placeholders, config/recovery/booster_6dof.toml):
//   flow in the body frame w = R^T v_air; crossflow angle a = atan2(|w_perp|, |w_x|) in [0, 90 deg];
//   axial force   -qbar S CA(M) sign(w_x) x_B       (opposes the motion along the axis)
//   normal force  -qbar S CNa(M) a  w_perp/|w_perp| (opposes the crossflow; linear, no stall)
//   moment        (x_cp(M) - x_cg) x_B  x  normal force   (x from the base, metres)
//   Ideal mode (RB-08(a)): the attitude is the commanded direction, omega = 0, and the aerodynamics
//   are taken at zero angle of attack: -qbar S CA(M) v_air/|v_air|, exactly the 3-DoF drag when CA = Cd.
//
// Mass properties (RB-02, placeholders): dry structure as a thin cylindrical shell of length L and
// radius R with its centre of mass at x_cg_dry; propellant as a solid cylinder of radius R and bulk
// density rho_p settled at the base (height m_p / (rho_p pi R^2)). The rate of change of inertia is
// neglected in the Euler equations (documented simplification).
//
// Integration: fixed-step RK4 (E4-A1, item 3). The quaternion is renormalised after every step.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "core/quaternion.hpp"
#include "core/vec3.hpp"
#include "orbit/frames.hpp"
#include "orbit/recovery.hpp"

namespace vtvl::orbit::recovery6 {

using X = std::array<double, 15>;
enum class Mode { Ideal, Free };

struct Table {             // y(Mach), linear between points, held constant outside
    std::vector<double> mach;
    std::vector<double> value;
    [[nodiscard]] double at(double m) const;
};

struct Body {              // RB-02, RB-03 (UNRESOLVED placeholders)
    double length{70.0};             // m
    double x_cg_dry{28.0};           // m from the base
    double propellant_density{830.0};// kg/m^3, bulk, settled at the base
    Table ca{{0.0}, {1.0}};          // axial force coefficient
    Table cn_alpha{{0.0}, {2.0}};    // normal force slope [1/rad]
    Table x_cp{{0.0}, {38.5}};       // centre of pressure, m from the base (engines-first flight)
    void validate(double radius) const;
};

struct MassProperties {
    double mass{0.0};
    double x_cg{0.0};      // m from the base
    double i_axial{0.0};   // kg m^2 about x_B through the centre of mass
    double i_trans{0.0};   // kg m^2 about y_B (= z_B)
};
[[nodiscard]] MassProperties mass_properties(const recovery::Booster& b, const Body& body, double mass);

struct AeroLoad {
    core::Vec3 force_b;    // N, body frame
    core::Vec3 moment_b;   // N m, body frame, about the centre of mass
    double alpha{0.0};     // crossflow angle [rad]
    double mach{0.0};
    double qbar{0.0};
};
// The free-mode aerodynamic load for the body-frame air velocity w_b, density rho and sound speed a.
[[nodiscard]] AeroLoad aero_load(const recovery::Booster& b, const Body& body, const MassProperties& mp, const core::Vec3& w_b,
                                 double rho, double sound_speed);

struct Command {           // one held segment (from recovery::Command)
    core::Vec3 u{1.0, 0.0, 0.0};
    double fraction{0.0};
    double accel{0.0};     // commanded thrust acceleration [m/s^2]; inf: as much as allowed
};

[[nodiscard]] X rhs(const recovery::Booster& b, const Body& body, const recovery::Environment& env, const Command& c, Mode mode,
                    const X& x);
[[nodiscard]] X rk4(const recovery::Booster& b, const Body& body, const recovery::Environment& env, const Command& c, Mode mode,
                    const X& x, double h);

// Euler's equations for a body with principal moments (i_axial, i_trans, i_trans) and torque m_b.
[[nodiscard]] core::Vec3 omega_dot(const MassProperties& mp, const core::Vec3& w, const core::Vec3& m_b);
// The attitude whose +x axis is u (the other axes from the smallest rotation of +x onto u).
[[nodiscard]] core::Quaternion attitude_along(const core::Vec3& u);

[[nodiscard]] X from_3dof(const recovery::Y& y, const core::Vec3& u);  // omega 0, attitude along u

struct Sample {
    double t{0.0};
    X x{};
};
struct Replay {
    std::vector<Sample> samples;   // at every segment end
    long steps{0};
};
// Replay a 3-DoF command record with fixed step <= dt (each segment split into equal steps).
[[nodiscard]] Replay replay(const recovery::Booster& b, const Body& body, const recovery::Environment& env,
                            const std::vector<recovery::Command>& commands, double t0, const recovery::Y& y0, double dt, Mode mode);

// --- RB-b: actuators and the attitude controller (RB-04, RB-05, RB-07; UNRESOLVED placeholders) ---------
//
// Sampled-data control at a fixed period: each period the controller turns the attitude error into a
// torque demand, allocates it (engine gimbal when an engine is lit, then the grid fins, then RCS; roll
// by RCS only), and the actuators move toward their targets with the Phase 6 law (first-order lag,
// exact over the period, then the rate limit, then the deflection limit). Inputs are held over the
// period (zero-order hold).
//   gimbal: thrust direction in the body d = (sqrt(1 - sy^2 - sz^2), sy, sz), sy = sin(dy), sz = sin(dz),
//           applied at the base (x = 0): torque x_cg F (0, d_z, -d_y)
//   fins:   control force qbar S_fin CN_delta (0, delta_y, delta_z) at x_fin (their contribution to
//           static stability is inside the body x_cp placeholder of RB-a); hinge moment = force x arm
//   RCS:    a torque, each axis limited to rcs_torque_max
//   controller: tau_d = I (wn^2 e - 2 zeta wn omega) on pitch and yaw (e: rotation vector from the body
//           +x axis to the commanded direction, in the body frame), tau_d,x = -I_axial 2 zeta wn omega_x
struct Actuation {
    double control_period{0.02};       // s
    double gimbal_limit_deg{8.0};
    double gimbal_rate_deg_s{15.0};
    double gimbal_tau{0.05};           // s
    double fin_area{4.0};              // m^2, per fin pair (each control axis)
    double fin_cn_delta{2.0};          // 1/rad
    double fin_x{66.0};                // m from the base
    double fin_limit_deg{25.0};
    double fin_rate_deg_s{30.0};
    double fin_tau{0.1};               // s
    double fin_hinge_arm{0.3};         // m, for the hinge-moment indicator
    double rcs_torque_max{8.0e6};      // N m per axis (RB-D1)
    double wn{1.5};                    // rad/s, controller bandwidth
    double zeta{0.8};
    // DC-3 glide study (G-A2 candidate, off by default): the pitch and yaw torque demand also cancels the modelled
    // aerodynamic moment at the current state (tau_d -= M_aero), so the PD loop holds the commanded direction without
    // the steady error M_aero / (I wn^2). The model is the vehicle's own (perfect knowledge, a placeholder).
    bool aero_feedforward{false};
    void validate() const;
};

struct Inputs {                        // held over one control period
    double gimbal_y{0.0}, gimbal_z{0.0};   // rad
    double fin_y{0.0}, fin_z{0.0};         // rad
    core::Vec3 rcs;                        // N m, body frame
};

// Free-mode dynamics with actuator inputs (rhs(... Free ...) is this with zero inputs).
[[nodiscard]] X rhs_inputs(const recovery::Booster& b, const Body& body, const Actuation& act, const recovery::Environment& env,
                           const Command& c, const Inputs& in, const X& x);

struct ControlStats {
    double max_error_deg{0.0};         // attitude error, every control step
    double max_error_after_settle_deg{0.0};  // excluding the settle window after each command change > 5 deg
    double rms_error_deg{0.0};
    double max_gimbal_deg{0.0};
    double max_fin_deg{0.0};
    double max_fin_hinge_nm{0.0};
    double max_rcs_nm{0.0};
    double gimbal_saturated_s{0.0};
    double fin_saturated_s{0.0};
    double rcs_saturated_s{0.0};
    long control_steps{0};
};
struct ControlledReplay {
    Replay replay;
    ControlStats stats;
};
// Replay a 3-DoF command record with the controller tracking each segment's commanded direction.
[[nodiscard]] ControlledReplay replay_controlled(const recovery::Booster& b, const Body& body, const Actuation& act,
                                                 const recovery::Environment& env, const std::vector<recovery::Command>& commands,
                                                 double t0, const recovery::Y& y0, double settle_s = 3.0);

// Shared by the guided flight (booster6dof_guided.cpp); defined in booster6dof.cpp.
namespace detail {
struct Atmo;
[[nodiscard]] core::Vec3 gravity_j2(const core::Vec3& r);
[[nodiscard]] core::Vec3 air_velocity(const recovery::Environment& e, const core::Vec3& r, const core::Vec3& v, const Geodetic& g);
[[nodiscard]] double thrust_n(const recovery::Booster& b, const Command& c, double m, double p);
[[nodiscard]] X rk4_inputs(const recovery::Booster& b, const Body& body, const Actuation& act, const recovery::Environment& env,
                           const Command& c, const Inputs& in, const X& x, double h);
}  // namespace detail
// One control period: the attitude controller, the allocation and the actuator law (RB-b).
[[nodiscard]] Inputs control_step(const recovery::Booster& b, const Body& body, const Actuation& act, const recovery::Environment& env,
                                  const Command& c, const core::Vec3& u_cmd, const X& x, Inputs in, double h, bool after_settle,
                                  ControlStats& st, double& sum_sq);

}  // namespace vtvl::orbit::recovery6
