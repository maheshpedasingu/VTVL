// point_mass.hpp - 3-DOF translational dynamics of a variable-mass vehicle (model M-1).
//
// State: position r_L [m], velocity v_L [m/s], mass m [kg], actual throttle eta [-].
//
//     dr/dt   = v
//     dv/dt   = (T(eta, p_a) d + F_D) / m + g(z)    <- control-volume form: no "v dm/dt"
//     dm/dt   = -mdot(eta)                             term (baseline audit A-P2)
//     deta/dt = throttle_rate(target, eta)   (0 for the instant engine model)
//
// Over one tick the commanded thrust direction d, the throttle TARGET and the
// pad flag are held constant (zero-order hold). Thrust, mass flow and drag are
// re-evaluated inside every RK4 stage from the state, so they follow eta, the
// altitude (ambient pressure, density) and the velocity continuously.
//
// Pad constraint: while on the pad, acceleration is zero until the net upward
// force becomes positive; decided at the start of each tick (resolution 1 tick).
// Legs and contact replace this in Phase 7.
#pragma once

#include <algorithm>

#include "core/vec3.hpp"
#include "world/aero.hpp"
#include "world/atmosphere.hpp"
#include "world/engine.hpp"
#include "world/gravity.hpp"

namespace vtvl::world {

struct PointMassState {
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    double m_kg{0.0};
    double eta{0.0};  // actual throttle, 0..1
};

[[nodiscard]] inline PointMassState operator+(const PointMassState& a, const PointMassState& b) {
    return {a.r_L + b.r_L, a.v_L + b.v_L, a.m_kg + b.m_kg, a.eta + b.eta};
}
[[nodiscard]] inline PointMassState operator*(double s, const PointMassState& a) {
    return {s * a.r_L, s * a.v_L, s * a.m_kg, s * a.eta};
}

// Everything the derivative needs that is not part of the state.
struct DynamicsContext {
    const GravityParams* gravity{nullptr};
    const AtmosphereParams* atmosphere{nullptr};
    const DragParams* drag{nullptr};
    const EngineParams* engine{nullptr};
    EngineDynamics engine_dynamics{EngineDynamics::Instant};
    core::Vec3 thrust_dir_L{0.0, 0.0, 1.0};  // held over the tick
    double throttle_target{0.0};             // held over the tick
    bool propellant_available{true};
    bool on_pad{false};
};

// Forces and flows at one state: shared by the derivative, the pad check and telemetry.
struct ForceReport {
    AtmosphereState atmosphere;
    EngineOutput engine;
    DragResult drag;
    core::Vec3 thrust_L{};
    core::Vec3 gravity_accel_L{};
};

[[nodiscard]] inline ForceReport evaluate_forces(const PointMassState& y, const DynamicsContext& c) {
    ForceReport f;
    f.atmosphere = atmosphere(*c.atmosphere, y.r_L.z);
    const double eta = std::clamp(y.eta, 0.0, 1.0);
    f.engine = engine_output(*c.engine, eta, f.atmosphere.pressure_pa, c.propellant_available);
    f.thrust_L = f.engine.thrust_n * c.thrust_dir_L;
    f.drag = drag(*c.drag, f.atmosphere, y.v_L);  // no wind yet (ENV-03, Phase 8)
    f.gravity_accel_L = gravity_L(*c.gravity, y.r_L);
    return f;
}

[[nodiscard]] inline PointMassState point_mass_derivative(const PointMassState& y, const DynamicsContext& c) {
    const ForceReport f = evaluate_forces(y, c);
    const double eta_dot =
        (c.engine_dynamics == EngineDynamics::FirstOrder) ? throttle_rate(*c.engine, c.throttle_target, y.eta) : 0.0;
    if (c.on_pad) {
        return {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, -f.engine.mass_flow_kg_s, eta_dot};
    }
    const core::Vec3 accel = (1.0 / y.m_kg) * (f.thrust_L + f.drag.force_L) + f.gravity_accel_L;
    return {y.v_L, accel, -f.engine.mass_flow_kg_s, eta_dot};
}

// The pad holds the vehicle while the net vertical force is not upward.
[[nodiscard]] inline bool remains_on_pad(const PointMassState& y, const DynamicsContext& c) {
    const ForceReport f = evaluate_forces(y, c);
    const double net_up = f.thrust_L.z + f.drag.force_L.z + y.m_kg * f.gravity_accel_L.z;
    return net_up <= 0.0;
}

}  // namespace vtvl::world
