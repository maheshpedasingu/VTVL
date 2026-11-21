// point_mass.hpp - 3-DOF translational dynamics of a variable-mass vehicle (model M-1).
//
// State: position r_L [m], velocity v_L [m/s], mass m [kg], all in the local
// frame L. Over one integration step the engine command is held constant
// (zero-order hold), so thrust force F_T and mass flow mdot are constants:
//
//     dr/dt = v
//     dv/dt = F_T / m + g(r)        <- control-volume form: no extra "v dm/dt" term
//     dm/dt = -mdot                    (baseline audit A-P2)
//
// Pad constraint: while the vehicle sits on the pad, the pad pushes back with
// whatever force stops it sinking, so acceleration is zero until the net
// upward force becomes positive (liftoff). The on-pad flag is decided at the
// start of each step, so liftoff time is resolved to one tick (1 ms by default).
// A proper leg and contact model replaces this in Phase 7.
#pragma once

#include "core/vec3.hpp"
#include "world/gravity.hpp"

namespace vtvl::world {

struct PointMassState {
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    double m_kg{0.0};
};

// Algebra needed by the generic RK4 step.
[[nodiscard]] inline PointMassState operator+(const PointMassState& a, const PointMassState& b) {
    return {a.r_L + b.r_L, a.v_L + b.v_L, a.m_kg + b.m_kg};
}
[[nodiscard]] inline PointMassState operator*(double s, const PointMassState& a) {
    return {s * a.r_L, s * a.v_L, s * a.m_kg};
}

// Inputs held constant over one step.
struct StepInputs {
    core::Vec3 thrust_L{};      // thrust force [N] in L
    double mass_flow_kg_s{0.0};  // propellant leaving [kg/s], >= 0
    bool on_pad{false};          // true: pad constraint active for this step
};

[[nodiscard]] inline PointMassState point_mass_derivative(const PointMassState& y, const StepInputs& in,
                                                          const GravityParams& gravity) {
    if (in.on_pad) {
        return {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, -in.mass_flow_kg_s};
    }
    const core::Vec3 accel = (1.0 / y.m_kg) * in.thrust_L + gravity_L(gravity, y.r_L);
    return {y.v_L, accel, -in.mass_flow_kg_s};
}

// Net vertical force decides whether the pad still holds the vehicle.
[[nodiscard]] inline bool remains_on_pad(const PointMassState& y, const StepInputs& in, const GravityParams& gravity) {
    const double net_up = in.thrust_L.z + y.m_kg * gravity_L(gravity, y.r_L).z;
    return net_up <= 0.0;
}

}  // namespace vtvl::world
