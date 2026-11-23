// propagator.hpp - numerical orbit propagation (Phase 12; ORB-01, ENV-10, decision E4/F1).
//
// Equations of motion in an Earth-centred inertial frame (J2000 axes):
//   dr/dt = v,  dv/dt = a_grav(r)
// Gravity models (fidelity levels G0, G1 of the expansion plan):
//   G0 point mass:  a = -mu r / |r|^3
//   G1 + J2:        a += -(3/2) J2 mu R^2 / |r|^5 [x (1 - 5 z^2/r^2), y (1 - 5 z^2/r^2), z (3 - 5 z^2/r^2)]
// integrated with DOP853 (dop853.hpp). Coast only: no thrust, no drag yet.
#pragma once

#include <string>
#include <vector>

#include "orbit/constants.hpp"
#include "orbit/dop853.hpp"
#include "orbit/elements.hpp"

namespace vtvl::orbit {

enum class Gravity { PointMass, J2 };

struct GravityModel {
    Gravity kind{Gravity::J2};
    double mu{earth::kMu};
    double radius{earth::kRadius};
    double j2{earth::kJ2};
};

[[nodiscard]] core::Vec3 gravity_acceleration(const GravityModel& g, const core::Vec3& r);

struct PropagationResult {
    State state;
    double t{0.0};
    long steps{0};
    long rejected{0};
    long evaluations{0};
    bool ok{false};
    std::string error;
};

[[nodiscard]] PropagationResult propagate(const State& s0, double t0, double t1, const GravityModel& g,
                                          const IntegrationOptions& opt = {});

// The state at each of `times` (increasing), integrating from one to the next.
[[nodiscard]] std::vector<PropagationResult> propagate_to(const State& s0, double t0, const std::vector<double>& times,
                                                          const GravityModel& g, const IntegrationOptions& opt = {});

}  // namespace vtvl::orbit
