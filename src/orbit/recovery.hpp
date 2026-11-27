// recovery.hpp - booster return to the launch site, 3-DoF (Phase 19; decisions H1, H2, S-08,
// P19-01 to P19-10; MATHEMATICAL_MODEL section 38).
//
// Point mass in the Earth-centred inertial frame (as ascent.hpp), state y = (r, v, m, ideal dv):
//   r'' = g_J2(r) + (F/m) u - rho |v_rel| v_rel Cd A / (2 m),   v_rel = v - omega_E z x r
//   m'  = -tau mdot_avail,   F = tau mdot_avail g0 Isp(p)
// mdot_avail = fraction x the rated liftoff flow (liftoff-rated thrust / (g0 Isp_SL)); the
// fraction is the engine subset of the burn (S-08: boostback 30 %; P19-13: landing 10 %; entry P19-02).
// tau = clamp(commanded thrust acceleration x m / F_avail, throttle_min, throttle_max), and the
// thrust acceleration is capped at max_accel_g (P19-09). The thrust direction u is a state of the
// guidance, turned at most turn_rate toward the commanded direction (S-08), engines on or off.
//
// Frames (S-08; all hypothetical test geometry, UNRESOLVED):
//   ECEF = rotate_z(ECI, -omega_E t) (ECEF = ECI at t = 0, as the ascent);
//   pad ENU: origin at the pad on the WGS 84 ellipsoid, +x east, +y north, +z up (geodetic);
//   tower frame: ENU at the tower base, the ellipsoid point below pad ENU (tower_e, tower_n, 0);
//   approach gate: the point gate_height above the ellipsoid at the tower (catch point + 100 m);
//   gate velocities: relative to the ground (ECEF), in the tower frame;
//   safe zone: the circle of zone_radius about the ellipsoid point below pad ENU (zone_e, zone_n),
//     distances measured in that point's local horizontal plane;
//   tower keep-out: horizontal distance from the tower's vertical axis (P19-07: any height).
// Impact: geodetic height 0 (P19-10).
//
// Flight (H1 profile, 3-DoF):
//   Flip -> Boostback (impact-point predictor-corrector, P19-04) -> Coast (engines first) ->
//   EntryBurn (if the predicted peak q or heating exceed the limits, P19-02) -> Descent ->
//   LandingBurn (ZEM/ZEV to the approach gate, ignition from a prediction search, P19-05) ->
//   gate evaluated. At each phase gate the remaining guided flight is predicted; if it cannot
//   reach the approach gate within every criterion, the booster aborts (P19-01): AbortFlip ->
//   AbortBurn (impact point to the zone centre, P19-06) -> AbortCoast -> impact.
//
// Reaching the approach gate is NOT tower capture (S-08). Nothing here assumes a recovery: the
// outcome, the propellant used and every margin are computed and reported.
#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "core/vec3.hpp"
#include "orbit/constants.hpp"

namespace vtvl::orbit::recovery {

inline constexpr double kG0 = 9.80665;

using Y = std::array<double, 8>;  // r, v (ECI), mass, ideal dv

struct Booster {
    double dry{0.0};                  // kg
    double isp_sl{0.0};
    double isp_vac{0.0};
    double liftoff_rated_thrust{0.0}; // N, at sea level, all engines (from the sized vehicle)
    double boostback_fraction{0.30};  // S-08
    double landing_fraction{0.10};    // P19-13 (supersedes S-08's 0.03)
    double entry_fraction{0.30};      // P19-02: the boostback subset
    double throttle_min{0.40};        // S-08 / P18-04
    double throttle_max{1.0};
    double max_accel_g{4.0};          // P19-09
    double turn_rate_deg{10.0};       // S-08
    double cd{1.0};                   // S-08 (engines first)
    double diameter{9.0};             // S-07 / P18-01
    double nose_radius{4.5};          // S-08, for the heating indicator
    [[nodiscard]] double area() const;
    // Rated mass flow of a burn using `fraction` of the engines [kg/s].
    [[nodiscard]] double mdot(double fraction) const;
    void validate() const;
};

struct Site {   // S-08, hypothetical test geometry (UNRESOLVED)
    double pad_latitude_deg{28.5};
    double tower_e{0.0};
    double tower_n{500.0};
    double catch_height{100.0};
    double gate_height{200.0};
    double zone_e{5000.0};
    double zone_n{0.0};
    double zone_radius{1000.0};
    double keepout_radius{2000.0};
    // P20-01 (downrange): when both are finite, the recovery site ("tower" in the code) is this
    // geodetic ground point instead of pad ENU (tower_e, tower_n), and zone_e / zone_n are offsets
    // in the SITE's local ENU (not the pad's). Set by downrange_site(); NaN: launch-site mode.
    double site_lat_deg{std::numeric_limits<double>::quiet_NaN()};
    double site_lon_deg{std::numeric_limits<double>::quiet_NaN()};
    bool downrange() const { return std::isfinite(site_lat_deg) && std::isfinite(site_lon_deg); }
    void validate() const;
};

struct GateTolerance {   // S-08, UNRESOLVED
    double horizontal_position{5.0};   // <= [m]
    double vertical_position{5.0};     // |error| <= [m]
    double horizontal_speed{2.0};      // <= [m/s]
    double vertical_speed{5.0};        // |v_up - 0| <= [m/s]
};

struct Limits {   // S-08 / H2, UNRESOLVED
    double q_limit{60e3};             // Pa
    double heat_limit{1e6};           // W/m^2 (Sutton-Graves)
    double entry_interface{70e3};     // m (Part 1 section 2.2)
};

struct Guidance {   // P19-03 to P19-08 (proposed)
    double flip_tolerance_deg{1.0};
    double boostback_tolerance{50.0};   // m
    double landing_plan_throttle{0.8};
    double ignition_grid{0.5};          // s
    double abort_margin{0.5};           // of the zone radius
    double dt{0.1};                     // guidance update [s]
    bool boostback_vertical{true};      // P19-11/P19-14 (approved): the impact-point burns may also steer upward
    // P20-02 (approved, UNRESOLVED): entry-burn steering. 0: the P19-02 retrograde burn (ends when the
    // predicted peaks are within the limits). > 0: retrograde tilted toward the impact correction by
    // at most this angle; ends when the peaks are within the limits AND the predicted miss is <=
    // entry_miss_tolerance; never uses the landing reserve, recomputed every reserve_update seconds.
    double entry_tilt_max_deg{0.0};
    double entry_miss_tolerance{50.0};  // m
    double reserve_update{1.0};         // s
};

// P20-04 (approved, UNRESOLVED): the atmosphere as flown (dispersions). Nominal: 1, no wind.
struct Environment {
    double density_scale{1.0};          // x USSA-1976 density
    double wind_east{0.0};              // m/s, local east at the vehicle, below the ceiling
    double wind_north{0.0};             // m/s, local north
    double wind_ceiling{20000.0};       // m (geodetic); no wind above
};

// Events (depletion, ground, reserve floor) are located by bisection on re-integration to this
// width [s] (E4-A1: event-location settings documented and reported).
inline constexpr double kEventLocationTolerance = 1e-9;

struct Options {
    double rtol{1e-9};
    double atol{1e-6};
    double max_steps_per_second{200'000.0};
    // ANALYSIS ONLY (never a verdict): fly the guided return without the phase-gate predictions
    // and aborts (P19-01), to measure what the return itself does and needs. Labelled.
    bool abort_enabled{true};
    Environment env;                    // the guidance predicts with the same atmosphere (no estimator)
};

enum class Phase { Flip, Boostback, Coast, EntryBurn, Descent, LandingBurn, AbortFlip, AbortBurn, AbortCoast, Done };
[[nodiscard]] const char* to_string(Phase p);

enum class Outcome {
    None,
    GateReached,          // every approach-gate criterion met (NOT capture)
    GateMissed,           // the landing burn ended at the gate time outside a criterion
    AbortInZone,          // aborted; predicted and actual impact in the zone; keep-out respected
    AbortFailed,          // aborted; impact outside the zone, or the keep-out was entered
    PropellantDepleted,   // ran dry during a burn that had to finish (then fell ballistically)
    GroundImpact,         // reached the ground outside an abort (unplanned)
    InvalidInput,
};
[[nodiscard]] const char* to_string(Outcome o);

// Frame helpers (documented above; exposed for tests).
struct Frames {
    core::Vec3 pad;        // ECEF
    core::Vec3 e, n, u;    // pad ENU axes in ECEF
    core::Vec3 tower;      // tower base, ECEF (on the ellipsoid)
    core::Vec3 te, tn, tu; // tower frame axes
    core::Vec3 gate;       // ECEF
    core::Vec3 zone;       // zone centre, ECEF (on the ellipsoid)
    core::Vec3 ze, zn;     // zone horizontal axes
};
[[nodiscard]] Frames make_frames(const Site& s);
[[nodiscard]] core::Vec3 eci_to_ecef(const core::Vec3& r, double t);
[[nodiscard]] core::Vec3 ground_velocity_ecef(const Y& y, double t);  // (v - omega x r), in ECEF
[[nodiscard]] core::Vec3 pad_enu(const Frames& f, const core::Vec3& r_ecef);

struct GateCheck {
    std::string name;
    double value{0.0};
    double limit{0.0};
    double margin{0.0};   // limit - |value| (positive: inside)
    bool pass{false};
};

struct Impact {
    bool found{false};
    double t{0.0};
    core::Vec3 ecef;
    double pad_e{0.0}, pad_n{0.0};       // impact in pad ENU (horizontal)
    double zone_distance{0.0};           // from the zone centre
    double tower_distance{0.0};          // horizontal, from the tower axis
    double peak_q{0.0};
    double peak_heat{0.0};
    double min_tower_distance{kInfDist};  // along the trajectory (keep-out, P19-07)
    static constexpr double kInfDist = std::numeric_limits<double>::infinity();
};

struct Command {   // one integrated segment, for replay by the independent Python reference
    double t{0.0};
    double t_end{0.0};
    Phase phase{Phase::Flip};
    core::Vec3 u;          // ECI unit thrust direction (also the attitude when coasting)
    double fraction{0.0};  // engine subset, 0 = coasting
    double accel_cmd{0.0}; // commanded thrust acceleration [m/s^2] (throttle from it)
};

// P20-01: the downrange recovery site from a separation state. The natural (no-burn) impact of
// (t, y) with the nominal atmosphere becomes the site; the abort zone centre is `uprange` metres
// from it, opposite the horizontal ground velocity at the impact (P20-03). Every other value of
// `base` is kept. Throws if there is no impact within the prediction horizon.
struct DownrangeSite {
    Site site;
    Impact natural;                 // with pad-ENU e, n of the impact
    double track_azimuth_deg{0.0};  // of the ground velocity at impact, from north toward east
    // P21-01 (burned site): what the nominal retrograde entry burn did, and where the site lies
    // from the natural impact (kept as the comparison baseline).
    bool burned{false};
    std::string entry_status;       // COMPLETE: the limits met; DEPLETED / GROUND / ...: they were not
    double entry_propellant{0.0};   // kg
    double entry_peak_q{0.0};       // predicted at the end of the burn [Pa]
    double entry_peak_heat{0.0};    // [W/m^2]
    double from_natural_m{0.0};     // horizontal distance natural impact -> site (natural's local ENU)
    double from_natural_azimuth_deg{0.0};
    Impact natural_impact;          // the natural impact (comparison baseline)
    double entry_t_end{0.0};        // end of the nominal entry burn
    std::vector<Command> commands;  // the segments from (t, y) to the end of the entry burn (for replay)
};
[[nodiscard]] DownrangeSite downrange_site(const Booster& b, const Site& base, double uprange, const Options& o, double t,
                                         const Y& y);

// P21-01 (approved): the site is the impact of the NOMINAL burned trajectory from (t, y): the coast,
// the P19-02 retrograde entry burn (no steering, no landing reserve) until the predicted peaks are
// within `lim`, then ballistic to the ground; nominal atmosphere. The landing burn is not part of
// it (the landing targets the site). The zone is `uprange` metres opposite the ground velocity at
// that impact. The natural impact is reported for comparison.
[[nodiscard]] DownrangeSite burned_site(const Booster& b, const Site& base, double uprange, const Limits& lim,
                                       const Guidance& g, const Options& o, double t, const Y& y);

// Ballistic prediction (no thrust) from (t, y) to the ground, with the flight's dynamics.
[[nodiscard]] Impact predict_impact(const Booster& b, const Site& site, const Options& o, double t, const Y& y);

struct Burn {
    std::string name;
    double t_start{0.0};
    double t_end{0.0};
    double propellant{0.0};    // kg
    double ideal_dv{0.0};      // m/s
};

// The guided return (no abort) predicted from a phase gate (P19-01): what the booster was
// expected to do if it continued. Recorded at the last phase gate evaluated.
struct Predicted {
    bool evaluated{false};
    Phase from{Phase::Done};
    double t{0.0};
    Outcome outcome{Outcome::None};
    std::string reason;
    std::vector<Burn> burns;
    std::vector<GateCheck> gate;
    double propellant_used{0.0};
    double propellant_left{0.0};
    double min_landing_tw{0.0};
    double peak_q{0.0};
    double peak_heat{0.0};
};

// P20-02: what the entry burn did.
struct EntryReport {
    std::string status{"NOT_FLOWN"};    // NOT_FLOWN, NOT_NEEDED, COMPLETE, INFEASIBLE, DEPLETED, GROUND
    std::string reason;
    double t_start{0.0};
    double t_end{0.0};
    double max_tilt_deg{0.0};           // the largest angle flown from retrograde (includes the turn-rate lag)
    double max_tilt_cmd_deg{0.0};       // the largest commanded steering angle (<= the tilt limit)
    double miss_start{0.0};             // predicted impact miss from the site [m]
    double miss_end{0.0};
    double peak_q_end{0.0};             // predicted peaks at the end [Pa], [W/m^2]
    double peak_heat_end{0.0};
    double propellant_used{0.0};        // kg
    double reserve_end{0.0};            // landing reserve at the end [kg] (NaN: landing infeasible)
    bool landing_feasible_end{false};
    Y y_end{};                          // the state at the end of the entry burn (P21-01)
};

struct Result {
    Outcome outcome{Outcome::None};
    std::string reason;          // why, in words (aborts: the predicted failure)
    Phase abort_phase{Phase::Done};
    double abort_time{0.0};
    Y abort_state{};
    double t_end{0.0};
    Y y_end{};
    std::vector<Burn> burns;
    std::vector<GateCheck> gate;   // at the gate time (landing), each criterion with its margin
    Impact impact;                 // for an abort or a fall
    Impact boostback_prediction;   // predicted impact at the end of the boostback
    double landing_ignition{0.0};
    double landing_time_to_go{0.0};
    double propellant_start{0.0};
    double propellant_left{0.0};
    double min_landing_tw{0.0};    // max landing thrust / weight at its worst point (lowest), as flown or predicted
    double peak_q{0.0};            // as flown, sampled every guidance step [Pa]
    double peak_heat{0.0};         // as flown, Sutton-Graves indicator [W/m^2]
    double min_tower_distance{std::numeric_limits<double>::infinity()};  // as flown, from the tower axis
    bool analysis_only{false};     // aborts were disabled (abort_enabled false)
    long steps{0};
    Predicted predicted;           // the last phase-gate prediction (P19-01)
    EntryReport entry;             // P20-02
    std::vector<Command> commands;
};

// Fly the return from (t0, y0) (the booster just after separation; its mass includes the
// return propellant).
[[nodiscard]] Result fly_return(const Booster& b, const Site& site, const GateTolerance& tol, const Limits& lim,
                                const Guidance& g, const Options& o, double t0, const Y& y0, bool keep_commands = false,
                                Phase start = Phase::Flip);
// start: Flip (the full return, from separation), Coast (after a boostback), EntryBurn (at the
// entry interface) or Descent (after the entry burn); the attitude starts along -v_rel for
// Coast/EntryBurn/Descent (engines first) and along +v_rel for Flip.

}  // namespace vtvl::orbit::recovery
