// rigid_body.hpp - 6-DOF dynamics of the variable-mass vehicle (models M-1, M-2,
// M-3; requirements DYN-01 to DYN-04).
//
// State: CoM position r_L and velocity v_L (local frame L), attitude q_LB
// (body -> local), body rates w_B, mass m, actual throttle eta.
//
//   dr/dt   = v
//   dv/dt   = R(q) (F_T + F_A) / m + g(z)            control-volume form (A-P2)
//   dq/dt   = 1/2 q (x) [0, w]                        M-3
//   J dw/dt = M - w x (J w) - (dJ/dt) w - D w          M-2
//   dm/dt   = -mdot
//   deta/dt = throttle_rate(target, eta)              (0 for the instant engine)
//
//   F_T = T d_B, acting at the gimbal pivot (x = 0); d_B is the nozzle axis:
//         d_B = Rz(delta_yaw) Ry(delta_pitch) x_b
//             = (cos(dy) cos(dp), sin(dy) cos(dp), -sin(dp))
//   M   = r_pivot x F_T + r_cp x F_A,   r_pivot = -x_cm x_b,  r_cp = (x_cp - x_cm) x_b
//   J   = diag(J_roll, J_t, J_t) about the CoM (M-7), dJ/dt = (dJ/dm_p)(-mdot)
//   D   = mdot [ |r_e|^2 I - r_e r_e^T + (R_e^2 / 4)(I + x_b x_b^T) ]     jet damping
//         r_e = r_pivot + x_e d_B  (nozzle exit centre relative to the CoM),
//         R_e = exit radius. The R_e term is the finite exit-plane correction of
//         Nanjangud & Eke (arXiv:1807.01575, eqs. 1-2): mdot R_e^2/2 about the
//         roll axis, mdot R_e^2/4 about the transverse axes.
//
// Signs: a positive pitch deflection tilts the nozzle so that thrust gains a
// -z_b component; the resulting moment about the CoM is -T x_cm sin(dp) about
// y_b. The flight software (Phase 6) must use the same convention.
//
// Assumptions (MATHEMATICAL_MODEL.md, M-2): no internal propellant flow terms
// (steady, non-whirling flow), liquid moves as a rigid body with its tank, the
// CoM's drift through the structure (|dx_cm/dt| < 0.02 m/s for VTVL-H1) adds
// no further terms. Gimbal angles are applied instantly (actuator dynamics: Phase 6).
//
// Held over a tick (zero-order hold): gimbal angles, throttle target, pad flag.
//
// Pad constraint: while on the pad, the vehicle cannot move or rotate; mass and
// throttle still evolve. It is released at the first tick at which the net
// upward force is positive. Legs and contact replace this in Phase 7.
#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

#include "core/frames.hpp"
#include "core/mat3.hpp"
#include "core/quaternion.hpp"
#include "core/vec3.hpp"
#include "world/aero.hpp"
#include "world/atmosphere.hpp"
#include "world/engine.hpp"
#include "world/gravity.hpp"
#include "world/mass_properties.hpp"

namespace vtvl::world {

struct VehicleState {
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    core::Vec3 w_B{};
    double m_kg{0.0};
    double eta{0.0};  // actual throttle, 0..1
};

[[nodiscard]] inline VehicleState operator+(const VehicleState& a, const VehicleState& b) {
    return {a.r_L + b.r_L, a.v_L + b.v_L, a.q_LB + b.q_LB, a.w_B + b.w_B, a.m_kg + b.m_kg, a.eta + b.eta};
}
[[nodiscard]] inline VehicleState operator*(double s, const VehicleState& a) {
    return {s * a.r_L, s * a.v_L, s * a.q_LB, s * a.w_B, s * a.m_kg, s * a.eta};
}

// Upright: body x (the nose) along local up. A -90 deg rotation about y.
[[nodiscard]] inline core::Quaternion upright_attitude() {
    return core::from_axis_angle(core::kYHat, -std::numbers::pi / 2.0);
}

// Everything the derivative needs that is not part of the state.
struct DynamicsContext {
    const GravityParams* gravity{nullptr};
    const AtmosphereParams* atmosphere{nullptr};
    const AeroParams* aero{nullptr};
    const EngineParams* engine{nullptr};
    const MassModel* mass_model{nullptr};
    double dry_mass_kg{0.0};  // mass with no propellant at all
    EngineDynamics engine_dynamics{EngineDynamics::Instant};
    double gimbal_pitch_rad{0.0};  // held over the tick
    double gimbal_yaw_rad{0.0};    // held over the tick
    double throttle_target{0.0};   // held over the tick
    bool propellant_available{true};
    bool on_pad{false};
};

[[nodiscard]] inline core::Vec3 nozzle_axis_B(double pitch_rad, double yaw_rad) {
    return {std::cos(yaw_rad) * std::cos(pitch_rad), std::sin(yaw_rad) * std::cos(pitch_rad), -std::sin(pitch_rad)};
}

// Forces, moments and flows at one state: shared by the derivative, the pad
// check and telemetry, so they can never disagree.
struct ForceReport {
    AtmosphereState atmosphere;
    EngineOutput engine;
    AeroResult aero;
    MassProperties mass;
    core::Vec3 thrust_B{};
    core::Vec3 force_B{};   // thrust + aerodynamic force, body axes
    core::Vec3 moment_B{};  // about the CoM, body axes
    core::Vec3 gravity_accel_L{};
};

[[nodiscard]] inline ForceReport evaluate_forces(const VehicleState& y, const DynamicsContext& c) {
    ForceReport f;
    f.mass = mass_properties(*c.mass_model, std::max(0.0, y.m_kg - c.dry_mass_kg));
    f.atmosphere = atmosphere(*c.atmosphere, y.r_L.z);
    const double eta = std::clamp(y.eta, 0.0, 1.0);
    f.engine = engine_output(*c.engine, eta, f.atmosphere.pressure_pa, c.propellant_available);
    const core::Vec3 d_B = nozzle_axis_B(c.gimbal_pitch_rad, c.gimbal_yaw_rad);
    f.thrust_B = f.engine.thrust_n * d_B;
    // Air-relative velocity in body axes (no wind yet: ENV-03, Phase 8). Body
    // rotation adds velocity at the CP; that damping term is not modelled.
    f.aero = aero_force(*c.aero, f.atmosphere, core::inverse_rotate(y.q_LB, y.v_L));
    f.force_B = f.thrust_B + f.aero.force_B;
    const core::Vec3 r_pivot{-f.mass.x_cm_m, 0.0, 0.0};
    const core::Vec3 r_cp{c.aero->center_of_pressure_x_m - f.mass.x_cm_m, 0.0, 0.0};
    f.moment_B = core::cross(r_pivot, f.thrust_B) + core::cross(r_cp, f.aero.force_B);
    f.gravity_accel_L = gravity_L(*c.gravity, y.r_L);
    return f;
}

[[nodiscard]] inline VehicleState vehicle_derivative(const VehicleState& y, const DynamicsContext& c) {
    const ForceReport f = evaluate_forces(y, c);
    const double mdot = f.engine.mass_flow_kg_s;
    const double eta_dot =
        (c.engine_dynamics == EngineDynamics::FirstOrder) ? throttle_rate(*c.engine, c.throttle_target, y.eta) : 0.0;
    if (c.on_pad) {
        return {{}, {}, {0.0, 0.0, 0.0, 0.0}, {}, -mdot, eta_dot};
    }
    const core::Vec3 accel = (1.0 / y.m_kg) * core::rotate(y.q_LB, f.force_B) + f.gravity_accel_L;

    // Rotational dynamics (M-2) with the diagonal central inertia tensor.
    const core::Vec3& w = y.w_B;
    const core::Vec3 j{f.mass.j_roll, f.mass.j_transverse, f.mass.j_transverse};
    const core::Vec3 jw{j.x * w.x, j.y * w.y, j.z * w.z};
    const core::Vec3 jdot{-mdot * f.mass.dj_roll_dm, -mdot * f.mass.dj_transverse_dm,
                          -mdot * f.mass.dj_transverse_dm};
    core::Vec3 rhs = f.moment_B - core::cross(w, jw) - core::Vec3{jdot.x * w.x, jdot.y * w.y, jdot.z * w.z};
    if (mdot > 0.0) {
        const core::Vec3 d_B = nozzle_axis_B(c.gimbal_pitch_rad, c.gimbal_yaw_rad);
        const core::Vec3 r_e = core::Vec3{-f.mass.x_cm_m, 0.0, 0.0} + c.engine->nozzle_exit_x_m * d_B;
        const double re2 = c.engine->nozzle_exit_area_m2 / std::numbers::pi;  // exit radius squared
        // D w = mdot [ |r_e|^2 w - r_e (r_e . w) + R_e^2/4 (w + x_b (x_b . w)) ]
        const core::Vec3 dw = mdot * (core::dot(r_e, r_e) * w - core::dot(r_e, w) * r_e +
                                      (re2 / 4.0) * (w + core::Vec3{w.x, 0.0, 0.0}));
        rhs = rhs - dw;
    }
    const core::Vec3 w_dot{rhs.x / j.x, rhs.y / j.y, rhs.z / j.z};
    return {y.v_L, accel, core::quaternion_derivative(y.q_LB, w), w_dot, -mdot, eta_dot};
}

// The pad holds the vehicle while the net vertical force is not upward.
[[nodiscard]] inline bool remains_on_pad(const VehicleState& y, const DynamicsContext& c) {
    const ForceReport f = evaluate_forces(y, c);
    const double net_up = core::rotate(y.q_LB, f.force_B).z + y.m_kg * f.gravity_accel_L.z;
    return net_up <= 0.0;
}

}  // namespace vtvl::world
