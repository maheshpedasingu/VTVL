// constants.hpp - DEFINED physical constants only.
//
// A constant belongs here only if it is exact by definition, so it can never
// be "wrong". Everything measured or assumed (Earth radius, vehicle data, ...)
// lives in configuration files with its source, not in code.
#pragma once

namespace vtvl::core {

// Standard acceleration of gravity [m/s^2]. Defined by the 3rd CGPM (1901).
// Used to convert specific impulse to effective exhaust velocity: c = Isp * g0.
inline constexpr double kStandardGravity = 9.80665;

}  // namespace vtvl::core
