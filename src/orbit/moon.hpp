// moon.hpp - analytic Moon for gravity level G2 (Phase 12c; decisions F2, F3).
//
// ANALYTIC MOON: a precessing ellipse, not an ephemeris. Every result that uses it says so.
// Mean ecliptic elements at 2000-01-01.5 TDB, fitted by JPL to DE405/LE405 (JPL Solar System
// Dynamics, "Planetary Satellite Mean Elements", ssd.jpl.nasa.gov/sats/elem/sep.html):
//   a 384400 km, e 0.0554, omega 318.15 deg, M 135.27 deg, i 5.16 deg, node 125.08 deg,
//   P 27.322 d (sidereal), apsidal period 5.997 yr (of omega), nodal period 18.600 yr.
// JPL notes these mean elements are not intended for ephemeris computation: the periodic
// perturbations (evection, variation, ...) are missing, so positions are off by thousands of
// km. The JPL ephemeris extract (F3) replaces this model; until then it serves for design, for
// the shape of Earth–Moon trajectories, and for tests.
// Motion: node regresses (dOmega/dt = -2 pi / 18.600 yr), argument of perigee advances
// (+2 pi / 5.997 yr), and the mean longitude L = Omega + omega + M advances at 2 pi / P, so
//   dM/dt = 2 pi / P - dOmega/dt - domega/dt.
// Ecliptic of J2000 to the ECI (J2000 equator) axes: rotation about x by the obliquity
// epsilon_0 = 84381.406 arcsec (IAU 2006; Astronomical Almanac constants).
// Years here are Julian years (365.25 d).
#pragma once

#include "orbit/elements.hpp"

namespace vtvl::orbit::moon {

inline constexpr double kGm = 4.9028e12;  // m^3/s^2 (Part 2, G2)

struct MeanOrbit {
    double a{384'400e3};
    double e{0.0554};
    double i_deg{5.16};
    double raan0_deg{125.08};
    double argp0_deg{318.15};
    double m0_deg{135.27};
    double period_days{27.322};
    double node_period_years{18.600};   // regression period (0: no regression)
    double apsis_period_years{5.997};   // period of omega (0: no advance)
};

inline constexpr double kObliquityJ2000 = 84381.406 / 3600.0 * 3.14159265358979323846 / 180.0;  // rad

// Position and velocity of the Moon relative to the Earth in ECI (J2000 axes) at TDB seconds
// since J2000. The velocity is the exact time derivative of the precessing ellipse.
[[nodiscard]] core::Vec3 position(double tdb_s, const MeanOrbit& orbit = {});
[[nodiscard]] State state(double tdb_s, const MeanOrbit& orbit = {});

}  // namespace vtvl::orbit::moon
