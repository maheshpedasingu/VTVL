// propagator.hpp - numerical orbit propagation (Phase 12; ORB-01, ENV-10, decision E4/F1).
//
// Equations of motion in an Earth-centred inertial frame (J2000 axes):
//   dr/dt = v,  dv/dt = a_grav(r)
// Gravity models (fidelity levels G0, G1, G2 of the expansion plan, decision F2):
//   G0 point mass:  a = -mu r / |r|^3
//   G1 + J2:        a += -(3/2) J2 mu R^2 / |r|^5 [x (1 - 5 z^2/r^2), y (1 - 5 z^2/r^2), z (3 - 5 z^2/r^2)]
//   G2 G1 + Moon:   a += -mu_M [ (r - r_M)/|r - r_M|^3 + r_M/|r_M|^3 ]
//                   (direct pull, minus the pull on the Earth, since the frame is Earth-centred);
//                   r_M from the ANALYTIC Moon (moon.hpp) at TDB = epoch_tdb_s + t.
//   G3 G1 + Moon + Sun, both from tabulated JPL ephemerides (ephemeris.hpp), same indirect
//                   form for each body; GM of each from its ephemeris header.
// integrated with DOP853 (dop853.hpp). Coast only: no thrust; drag only as the DC-4 DRAG-01 sensitivity (off by default).
#pragma once

#include <string>
#include <vector>

#include "orbit/constants.hpp"
#include "orbit/dop853.hpp"
#include "orbit/elements.hpp"
#include "orbit/ephemeris.hpp"
#include "orbit/moon.hpp"

namespace vtvl::orbit {

enum class Gravity { PointMass, J2, EarthMoon, EarthMoonSun };

struct GravityModel {
    Gravity kind{Gravity::J2};
    double mu{earth::kMu};
    double radius{earth::kRadius};
    double j2{earth::kJ2};
    // G2 only: the analytic Moon, and the TDB seconds since J2000 at propagation time t = 0.
    moon::MeanOrbit moon{};
    double moon_gm{moon::kGm};
    double epoch_tdb_s{0.0};
    // G3 only: tabulated Moon and Sun (not owned; must outlive the model). Their GMs come from
    // the ephemeris headers (moon_gm is ignored for G3).
    const Ephemeris* moon_ephemeris{nullptr};
    const Ephemeris* sun_ephemeris{nullptr};
    // DC-4 DRAG-01 (docs/specs/DC4_REFUELLING_LEFTOVERS.md; a SENSITIVITY, off when drag_bc is 0): an exponential
    // thermosphere rho = drag_rho_ref exp(-(h - drag_h_ref) / drag_scale) (h above the equatorial radius), the air
    // co-rotating with the Earth, acceleration -0.5 rho |v_air| v_air / drag_bc, drag_bc = m / (Cd A) [kg/m^2].
    double drag_bc{0.0};
    double drag_rho_ref{0.0};
    double drag_h_ref{0.0};
    double drag_scale{1.0};
};

// DRAG-01: the drag acceleration of a state (zero when drag_bc is 0).
[[nodiscard]] core::Vec3 drag_acceleration(const GravityModel& g, const core::Vec3& r, const core::Vec3& v);

// The Moon's state relative to the Earth that a model uses at propagation time t: the analytic
// Moon for G0 to G2, the ephemeris for G3.
[[nodiscard]] State moon_state(const GravityModel& g, double t);
[[nodiscard]] double moon_gm(const GravityModel& g);

// t: propagation time [s] (used by G2 for the Moon's position).
[[nodiscard]] core::Vec3 gravity_acceleration(const GravityModel& g, const core::Vec3& r, double t = 0.0);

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
