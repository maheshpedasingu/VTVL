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
// Gimbal actuator (M-8, PRP-05), first_order engine model only: each axis
//   d(delta)/dt = clamp((delta_cmd - delta) / tau_g, -rate_g, +rate_g)
// with delta_cmd held over the tick; the thrust uses the ACTUAL angles. With the
// instant model the executive sets delta = delta_cmd each tick.
// RCS (PRP-06): roll moment rcs_firing * 2 F arm about x_b while gas remains;
// d(rcs_gas)/dt = -|rcs_firing| 2 F / (Isp g0), also removed from m.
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

#include "core/constants.hpp"
#include "core/frames.hpp"
#include "core/mat3.hpp"
#include "core/quaternion.hpp"
#include "core/vec3.hpp"
#include "world/aero.hpp"
#include "world/atmosphere.hpp"
#include "world/engine.hpp"
#include "world/landing_gear.hpp"
#include "world/wind.hpp"
#include "world/gravity.hpp"
#include "world/mass_properties.hpp"

namespace vtvl::world {

struct VehicleState {
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    core::Vec3 w_B{};
    double m_kg{0.0};          // total, including propellant and RCS gas
    double eta{0.0};           // actual throttle, 0..1
    double gimbal_pitch{0.0};  // actual gimbal angles [rad] (Phase 6: actuator state)
    double gimbal_yaw{0.0};
    double rcs_gas_kg{0.0};    // RCS nitrogen remaining
};

[[nodiscard]] inline VehicleState operator+(const VehicleState& a, const VehicleState& b) {
    return {a.r_L + b.r_L,   a.v_L + b.v_L, a.q_LB + b.q_LB, a.w_B + b.w_B, a.m_kg + b.m_kg, a.eta + b.eta,
            a.gimbal_pitch + b.gimbal_pitch, a.gimbal_yaw + b.gimbal_yaw, a.rcs_gas_kg + b.rcs_gas_kg};
}
[[nodiscard]] inline VehicleState operator*(double s, const VehicleState& a) {
    return {s * a.r_L,          s * a.v_L,          s * a.q_LB,         s * a.w_B, s * a.m_kg, s * a.eta,
            s * a.gimbal_pitch, s * a.gimbal_yaw,   s * a.rcs_gas_kg};
}

// Roll-control thrusters (PRP-06): two pairs of cold-gas thrusters firing
// tangentially at radius `arm_m`, producing a pure roll couple (no net force).
// One direction fires two thrusters: torque = 2 F arm, gas flow 2 F / (Isp g0).
struct RcsParams {
    double thrust_n{0.0};        // per thruster
    double arm_m{0.0};
    double isp_s{0.0};
    double min_on_time_s{0.0};   // shortest valve opening: sets the minimum impulse bit
    double nominal_gas_kg{0.0};  // full load (the RCS-gas part of the mass model)
};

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
    const RcsParams* rcs{nullptr};
    double dry_mass_kg{0.0};  // mass with no propellant, with a FULL RCS gas load
    EngineDynamics engine_dynamics{EngineDynamics::Instant};
    double gimbal_pitch_rad{0.0};  // COMMANDED gimbal angles, held over the tick
    double gimbal_yaw_rad{0.0};    // (first_order: the actuator state follows them)
    double throttle_target{0.0};   // held over the tick
    int rcs_firing{0};             // -1, 0, +1: roll thrusters firing this tick
    bool propellant_available{true};
    bool on_pad{false};
    const LegParams* legs{nullptr};  // Phase 7a: leg/ground contact (M-15)
    bool contact_enabled{false};     // legs push on the ground (off: the ground ends the run)
    const WindParams* wind{nullptr};  // Phase 8a (M-17)
    core::Vec3 wind_unsteady_L{};     // turbulence + gust, held over the tick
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
    core::Vec3 force_B{};   // thrust + aerodynamic + ground contact force, body axes
    core::Vec3 moment_B{};  // about the CoM, body axes (engine, aero, RCS, contact)
    ContactReport contact;
    core::Vec3 wind_L{};  // air velocity at the CoM (Phase 8a)
    double rcs_torque_n_m{0.0};
    double rcs_mass_flow_kg_s{0.0};
    core::Vec3 gravity_accel_L{};
};

// Mass properties at a state (M-7).
[[nodiscard]] inline MassProperties vehicle_mass_properties(const VehicleState& y, const DynamicsContext& c) {
    // Propellant = total - dry (which holds a FULL RCS load) + RCS gas already used.
    // Without an RCS model the gas never changes and the dry mass is the answer.
    double gas_fraction = 1.0;
    double gas_used = 0.0;
    if (c.rcs != nullptr && c.rcs->nominal_gas_kg > 0.0) {
        gas_fraction = y.rcs_gas_kg / c.rcs->nominal_gas_kg;
        gas_used = c.rcs->nominal_gas_kg - y.rcs_gas_kg;
    }
    return mass_properties(*c.mass_model, std::max(0.0, y.m_kg - c.dry_mass_kg + gas_used), gas_fraction);
}

[[nodiscard]] inline ForceReport evaluate_forces(const VehicleState& y, const DynamicsContext& c) {
    ForceReport f;
    f.mass = vehicle_mass_properties(y, c);
    f.atmosphere = atmosphere(*c.atmosphere, y.r_L.z);
    const double eta = std::clamp(y.eta, 0.0, 1.0);
    f.engine = engine_output(*c.engine, eta, f.atmosphere.pressure_pa, c.propellant_available);
    const core::Vec3 d_B = nozzle_axis_B(y.gimbal_pitch, y.gimbal_yaw);
    f.thrust_B = f.engine.thrust_n * d_B;
    // Air-relative velocity in body axes (no wind yet: ENV-03, Phase 8). Body
    // rotation adds velocity at the CP; that damping term is not modelled.
    // Air-relative velocity (Phase 8a): subtract the wind.
    core::Vec3 v_air_L = y.v_L;
    if (c.wind != nullptr && c.wind->enabled) {
        f.wind_L = mean_wind_L(*c.wind, y.r_L.z) + c.wind_unsteady_L;
        v_air_L = v_air_L - f.wind_L;
    }
    f.aero = aero_force(*c.aero, f.atmosphere, core::inverse_rotate(y.q_LB, v_air_L));
    f.force_B = f.thrust_B + f.aero.force_B;
    const core::Vec3 r_pivot{-f.mass.x_cm_m, 0.0, 0.0};
    const core::Vec3 r_cp{c.aero->center_of_pressure_x_m - f.mass.x_cm_m, 0.0, 0.0};
    f.moment_B = core::cross(r_pivot, f.thrust_B) + core::cross(r_cp, f.aero.force_B);
    if (c.rcs != nullptr && c.rcs_firing != 0 && y.rcs_gas_kg > 0.0) {
        f.rcs_torque_n_m = static_cast<double>(c.rcs_firing) * 2.0 * c.rcs->thrust_n * c.rcs->arm_m;
        f.rcs_mass_flow_kg_s = 2.0 * c.rcs->thrust_n / (c.rcs->isp_s * core::kStandardGravity);
        f.moment_B.x += f.rcs_torque_n_m;
    }
    if (c.contact_enabled && !c.on_pad && c.legs != nullptr && c.legs->count > 0) {
        f.contact = ground_contact(*c.legs, y.r_L, y.v_L, y.q_LB, y.w_B, f.mass.x_cm_m);
        f.force_B = f.force_B + f.contact.force_B;
        f.moment_B = f.moment_B + f.contact.moment_B;
    }
    f.gravity_accel_L = gravity_L(*c.gravity, y.r_L);
    return f;
}

[[nodiscard]] inline VehicleState vehicle_derivative(const VehicleState& y, const DynamicsContext& c) {
    const ForceReport f = evaluate_forces(y, c);
    const double mdot = f.engine.mass_flow_kg_s;
    const double eta_dot =
        (c.engine_dynamics == EngineDynamics::FirstOrder) ? throttle_rate(*c.engine, c.throttle_target, y.eta) : 0.0;
    double gp_dot = 0.0;
    double gy_dot = 0.0;
    if (c.engine_dynamics == EngineDynamics::FirstOrder) {
        const auto lag = [&](double cmd, double actual) {
            const double r = (cmd - actual) / c.engine->gimbal_time_constant_s;
            return std::clamp(r, -c.engine->gimbal_rate_limit_rad_s, c.engine->gimbal_rate_limit_rad_s);
        };
        gp_dot = lag(c.gimbal_pitch_rad, y.gimbal_pitch);
        gy_dot = lag(c.gimbal_yaw_rad, y.gimbal_yaw);
    }
    const double gas_dot = -f.rcs_mass_flow_kg_s;
    if (c.on_pad) {
        return {{}, {}, {0.0, 0.0, 0.0, 0.0}, {}, -mdot + gas_dot, eta_dot, gp_dot, gy_dot, gas_dot};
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
        const core::Vec3 d_B = nozzle_axis_B(y.gimbal_pitch, y.gimbal_yaw);
        const core::Vec3 r_e = core::Vec3{-f.mass.x_cm_m, 0.0, 0.0} + c.engine->nozzle_exit_x_m * d_B;
        const double re2 = c.engine->nozzle_exit_area_m2 / std::numbers::pi;  // exit radius squared
        // D w = mdot [ |r_e|^2 w - r_e (r_e . w) + R_e^2/4 (w + x_b (x_b . w)) ]
        const core::Vec3 dw = mdot * (core::dot(r_e, r_e) * w - core::dot(r_e, w) * r_e +
                                      (re2 / 4.0) * (w + core::Vec3{w.x, 0.0, 0.0}));
        rhs = rhs - dw;
    }
    const core::Vec3 w_dot{rhs.x / j.x, rhs.y / j.y, rhs.z / j.z};
    return {y.v_L, accel, core::quaternion_derivative(y.q_LB, w), w_dot, -mdot + gas_dot, eta_dot, gp_dot, gy_dot,
            gas_dot};
}

// The pad holds the vehicle while the net vertical force is not upward.
[[nodiscard]] inline bool remains_on_pad(const VehicleState& y, const DynamicsContext& c) {
    const ForceReport f = evaluate_forces(y, c);
    const double net_up = core::rotate(y.q_LB, f.force_B).z + y.m_kg * f.gravity_accel_L.z;
    return net_up <= 0.0;
}

}  // namespace vtvl::world
