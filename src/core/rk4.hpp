// rk4.hpp - one step of the classical fourth-order Runge-Kutta method.
//
// Solves dy/dt = f(t, y) by sampling the slope four times per step:
//   k1 = f(t,        y)
//   k2 = f(t + h/2,  y + h/2 k1)
//   k3 = f(t + h/2,  y + h/2 k2)
//   k4 = f(t + h,    y + h   k3)
//   y_next = y + h/6 (k1 + 2 k2 + 2 k3 + k4)
// Local error per step ~ h^5, global error over a fixed interval ~ h^4, so halving
// h divides the error by about 16 (verified by case V-12 in Phase 2).
//
// `State` can be any type with `State + State` and `double * State`
// (double, Vec3, Quaternion, and later the full vehicle state).
// Phase 1 uses it only for attitude kinematics (test V-05). The simulation
// executive that owns time stepping arrives in Phase 2.
#pragma once

namespace vtvl::core {

template <typename State, typename Derivative>
[[nodiscard]] State rk4_step(Derivative&& f, double t, const State& y, double h) {
    const State k1 = f(t, y);
    const State k2 = f(t + 0.5 * h, y + (0.5 * h) * k1);
    const State k3 = f(t + 0.5 * h, y + (0.5 * h) * k2);
    const State k4 = f(t + h, y + h * k3);
    return y + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

}  // namespace vtvl::core
