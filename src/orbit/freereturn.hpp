// freereturn.hpp - P3 free-return trajectory design (Phase 13; decisions E2, F5; ORB-03, TRF-V1).
//
// An impulsive translunar injection (TLI) from a circular parking orbit, designed so that the
// spacecraft swings past the Moon (unbound flyby) and returns to the Earth's entry interface
// without another burn. Gravity G2 (Earth with J2, ANALYTIC Moon). Design chain (Part 2, 3.2):
//   0. Geometry: the parking orbit lies in the Moon's orbital plane at arrival; the TLI point
//      is 170 deg (in the direction of motion) before the Moon's arrival position.
//   1. For aim points around the Moon (in its orbital plane, at the target perilune radius),
//      a Lambert arc (two-body Earth) gives the first guess, then Newton on the TLI dv vector
//      makes the G2 trajectory pass through the aim point at the arrival time.
//   2. The aim point whose trajectory returns closest to the target Earth perigee starts a
//      Newton correction of the dv vector to: perilune altitude, perilune in the Moon's orbital
//      plane, and the vacuum perigee radius of the return (flown on through the unmodelled
//      atmosphere), aiming at the perigee that gives the target entry angle on a parabolic
//      return: r_p = r_EI cos^2(gamma).
//   3. The perigee target is replaced by the entry flight-path angle (inertial) at the entry
//      interface altitude: the final design.
// Newton uses central-difference Jacobians and step halving. Every number is computed; nothing
// is hand-entered (ORB-03). The entry angle target is an input: its acceptance against the entry
// corridor (ENT-01) waits for the entry model.
#pragma once

#include <string>
#include <vector>

#include "orbit/propagator.hpp"

namespace vtvl::orbit::freereturn {

// IAU WGCCRE lunar reference sphere (Archinal et al. 2018).
inline constexpr double kMoonRadius = 1737.4e3;

struct Spec {
    double tli_tdb_s{0.0};             // TLI instant, TDB seconds since J2000
    double park_altitude{200e3};       // circular parking orbit (spherical altitude) [m]
    double flight_time_s{3.0 * 86400}; // first-guess time from TLI to the Moon
    double perilune_altitude{250e3};   // target, above the lunar reference sphere [m]
    double entry_fpa_deg{-6.5};        // target, inertial, at the entry interface (placeholder)
    double entry_altitude{120e3};      // entry interface, geodetic altitude [m]
    double max_days{14.0};             // give up looking for the return after this long
    double scan_step_deg{15.0};        // aim-point scan around the Moon
    // DC-4a (DC4-02): when park_given, the parking orbit is the circular orbit of this inclination and
    // ascending node (ECI, J2000 axes, at the TLI instant) instead of the Moon's orbital plane; the TLI
    // point lies tli_lead_deg (in the direction of motion) before the projection of the Moon's
    // first-guess arrival position on that plane. Everything after the geometry is unchanged.
    bool park_given{false};
    double park_inclination_deg{0.0};
    double park_raan_deg{0.0};
    double tli_lead_deg{170.0};
    // DC-5a (DC5-02): when state_given, the state just before TLI is this one (ECI, at tli_tdb_s), for
    // example the parking orbit propagated from insertion; no geometry is constructed.
    bool state_given{false};
    State tli_state{};
    // DC-6a (DC6-03): a site-targeted return. When site_given, a final stage replaces the design's "perilune in
    // the Moon's plane" condition and the perilune altitude by the site: the entry angle, and the site lying
    // site_downrange_m along the entry's ground track (ground-relative heading at the entry interface) and on it
    // (cross-track 0). The perilune altitude becomes an outcome.
    bool site_given{false};
    double site_lat_rad{0.0};          // geodetic
    double site_lon_rad{0.0};          // Earth-fixed
    double site_downrange_m{3'000e3};  // UNRESOLVED (DC6-03)
    // DC-6a sensitivity (corrections only, mcc::solve): the along-track position left free; the corrections keep
    // the cross-track position and the entry angle, and before the perilune the perilune altitude.
    bool site_cross_only{false};
    // Gravity G3 when both are given (JPL Moon and Sun), else G2 (ANALYTIC Moon).
    const Ephemeris* moon_ephemeris{nullptr};
    const Ephemeris* sun_ephemeris{nullptr};
};

struct Perilune {
    bool found{false};
    double t{0.0};               // since TLI [s]
    double altitude{0.0};        // above kMoonRadius [m]
    double out_of_plane{0.0};    // perilune offset along the Moon's orbit normal [m]
    double energy{0.0};          // specific energy relative to the Moon [J/kg] (> 0: flyby)
    double speed{0.0};           // relative to the Moon [m/s]
};

struct Entry {
    bool reached{false};
    double t{0.0};               // since TLI [s]
    double fpa_deg{0.0};         // inertial flight-path angle
    double speed{0.0};           // inertial [m/s]
    State state;                 // ECI
};

struct Analysis {
    bool ok{false};
    Perilune perilune;
    double return_perigee_radius{0.0};  // vacuum perigee of the return (atmosphere not modelled)
    Entry entry;
    double min_earth_altitude_after_perilune{0.0};
    std::string error;
};

// Fly the trajectory that starts with `s0` (ECI, just after the burn) at TLI.
[[nodiscard]] Analysis analyse(const State& s0, const Spec& spec);

// The site's position relative to an entry state (DC-6a): along-track distance from the entry point and signed
// cross-track distance (+ left of the track), on a sphere of the Earth's equatorial radius.
struct SiteGeometry {
    double along{0.0};
    double cross{0.0};
    double entry_lat_rad{0.0}, entry_lon_rad{0.0}, heading_rad{0.0};
};
[[nodiscard]] SiteGeometry site_geometry(const State& entry_eci, double entry_tdb_s, double site_lat_rad,
                                         double site_lon_rad);

struct Design {
    bool converged{false};
    std::string message;
    State park;            // parking-orbit state at TLI, before the burn (ECI)
    core::Vec3 dv{};       // TLI impulse (ECI)
    double aim_angle_deg{0.0};
    int newton_iterations[3]{0, 0, 0};
    int site_iterations{0};            // DC-6a final stage
    SiteGeometry site{};
    double park_inclination_deg{0.0};
    Analysis analysis;
};

[[nodiscard]] Design design(const Spec& spec);

// Unit normal of a prograde circular orbit with inclination i and ascending node raan (degrees).
[[nodiscard]] core::Vec3 orbit_normal(double inclination_deg, double raan_deg);

// The ascending nodes (degrees in [0, 360)) of the orbits of inclination i whose plane contains the
// direction m: two values, one if tangent, none if |declination of m| > i (DC-4a).
[[nodiscard]] std::vector<double> raans_containing(double inclination_deg, const core::Vec3& m);

// The Moon's position (ECI) at spec.flight_time_s after TLI, the first-guess arrival used by design().
[[nodiscard]] core::Vec3 moon_first_guess(const Spec& spec);

struct Sample {
    double t;
    State earth;      // ECI
    core::Vec3 moon;  // Moon position, ECI
};

// The designed trajectory every `step` seconds from TLI to the entry interface (or max_days).
[[nodiscard]] std::vector<Sample> trajectory(const State& s0, const Spec& spec, double step = 600.0);

}  // namespace vtvl::orbit::freereturn
