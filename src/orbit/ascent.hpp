// ascent.hpp - ascent of the sized two-stage vehicle to orbit (Phase 18, revised 18b and 18c;
// decisions E3, S-06, S-07, P17-01 as changed, P18-01 to P18-11; MATHEMATICAL_MODEL sections 35
// to 37; specification docs/specs/P18_06_10_11_REVISION.md).
//
// Point mass (3 degrees of freedom) in the Earth-centred inertial frame (ECI; equal to ECEF at
// t = 0, the Earth turning at omega_E about z). State y = (r, v, m, and four loss integrals):
//
//   r'' = g_J2(r) + (F/m) u - rho |v_rel| v_rel Cd(M) A / (2 m),   v_rel = v - omega_E z x r
//   m'  = -throttle mdot_max
//   F   = throttle mdot_max g0 Isp(p),   Isp(p) = Isp_vac - (Isp_vac - Isp_SL) p / 101325 Pa
//
// p, rho and the speed of sound (for the Mach number M) are U.S. Standard Atmosphere 1976 at
// the geodetic altitude, vacuum above 86 km. Isp(p) is the fixed-nozzle relation of P17-01.
//
// Thrust (S-06): mdot_max is the rated (throttle 1) flow: thrust-to-weight 1.4 at liftoff for the
// booster at sea-level Isp, 0.9 at ignition for the spacecraft at vacuum Isp.
// Throttle (P18-04): the command is the one that holds the thrust acceleration at its limit
// (4 g0), clamped to [throttle_min, throttle_max]. throttle_min = 0.40 is an UNRESOLVED engine
// assumption. If the clamp stops the throttle from holding the limit, the flight records the
// violation; it is not hidden. An optional dynamic-pressure limit (S-06: none) is checked, not
// flown to (no throttle bucket is modelled).
//
// Drag (S-07, LABELLED PLACEHOLDER): Cd(M) piecewise linear from a table (constant 0.5 by
// default), reference area of a 9 m diameter (P18-01).
//
// Flight (P18-02, P18-03, P18-08):
//   1. vertical rise along the pad's geodetic vertical until |v_rel| = pitch-over trigger (50 m/s,
//      preliminary, configurable);
//   2. pitch-over: thrust at the kick angle from the pad vertical, toward the launch azimuth,
//      until v_rel is the kick angle from the pad vertical;
//   3. gravity turn: thrust along v_rel until the booster's ascent propellant is used: MECO;
//   4. separation, an explicit event at MECO + separation_delay (0 s): the stages part with a
//      relative speed separation_dv (1 m/s, UNRESOLVED) along v_rel, momentum conserved; from
//      here the booster is flown as its own body (dry mass + return reserve, same drag);
//   5. spacecraft ignition, an explicit event: not before MECO + staging_coast (3 s, preliminary),
//      and only when the stages are at least min_clearance apart (2 m, UNRESOLVED) and the dynamic
//      pressure is at most ignition_max_q (1 kPa, UNRESOLVED). If the conditions are not met by
//      max_ignition_wait (10 s) after the planned time, the flight fails: ignition is never forced;
//   6. spacecraft: linear-tangent pitch, tan(theta) = a + b tau, above the local horizontal of the
//      instantaneous orbit plane, constant yaw psi; cutoff at tau = t_cut.
// `solve` finds (a, b, psi, t_cut) by Newton for a circular orbit of the target radius and
// inclination, and the kick angle that leaves the most propellant AMONG FEASIBLE TRAJECTORIES
// (orbit reached, every constraint met, propellant above the reserve). Every candidate is
// reported, feasible or not, with its reason.
//
// Losses (P18-05, along the inertial velocity direction v_hat):
//   gravity  int -g.v_hat dt,  drag  int -a_drag.v_hat dt,  steering  int (F/m)(1 - u.v_hat) dt,
// and the separation impulse's change of |v| is added to the ideal dv, so that
// ideal dv - (gravity + drag + steering) = |v_final| - |v_initial| exactly.
//
// Ground contact (P18-10): the geodetic height of the centre of mass minus ground_ref_offset
// (h_ref, 0 m: UNRESOLVED placeholder) reaching the WGS 84 ellipsoid (the terrain stand-in) is an
// event, armed after the vertical rise, located to 1e-10 s; it ends the flight with GROUND_IMPACT
// in every ascent phase. A configurable step limit ends it with STEP_LIMIT_EXCEEDED. Every flight
// records exactly one Termination, with the time, phase, state, height and integration counts.
//
// Exit gates AV-1 to AV-3 (P18-06): `evaluate_gates`, criteria in the specification section 2.
#pragma once

#include <array>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "core/vec3.hpp"
#include "orbit/constants.hpp"

namespace vtvl::orbit::ascent {

inline constexpr double kG0 = 9.80665;
inline constexpr double kSeaLevelPressure = 101325.0;
inline constexpr double kInf = std::numeric_limits<double>::infinity();

[[nodiscard]] double isp_at_pressure(double isp_sl, double isp_vac, double pressure);

struct StageSpec {
    double dry{0.0};
    double propellant{0.0};  // all of it, reserve included
    double reserve{0.0};     // kept for return / landing (not used in the ascent)
    double isp_sl{0.0};
    double isp_vac{0.0};
};

struct Vehicle {
    double payload{0.0};
    StageSpec booster;
    StageSpec ship;
    double booster_tw{1.4};     // S-06, at throttle 1
    double ship_tw{0.9};        // S-06, at throttle 1
    double max_accel_g{4.0};    // S-06: thrust-acceleration limit
    double throttle_min{0.40};  // P18-04: UNRESOLVED engine assumption
    double throttle_max{1.0};   // P18-04
    double q_limit{kInf};       // S-06: dynamic pressure recorded, not limited (checked if set)
    double ground_ref_offset{0.0};  // P18-10: h_ref, lowest point below the CoM [m] (UNRESOLVED placeholder)
    double diameter{9.0};       // S-07 / P18-01 PLACEHOLDER [m]
    std::vector<std::pair<double, double>> cd_mach{{0.0, 0.5}};  // S-07 PLACEHOLDER (Mach, Cd)

    [[nodiscard]] double liftoff_mass() const;
    [[nodiscard]] double ship_stack() const;     // spacecraft with all its propellant, plus payload
    [[nodiscard]] double booster_empty() const;  // booster after MECO: dry mass + return reserve
    [[nodiscard]] double area() const;
    [[nodiscard]] double cd(double mach) const;
    // Throws std::invalid_argument naming the first bad value.
    void validate() const;
};

struct Mission {
    double latitude_deg{28.5};                        // geodetic, S-01
    double target_radius{earth::kRadius + 200e3};     // as in the sizing (S-01)
    double inclination_deg{28.5};
    double pitchover_speed{50.0};       // P18-02: |v_rel| ending the vertical rise (preliminary)
    double separation_delay{0.0};       // P18-08: MECO to separation [s]
    double separation_dv{1.0};          // P18-08: relative speed of the stages (UNRESOLVED) [m/s]
    double staging_coast{3.0};          // P18-02: MECO to planned ignition (preliminary) [s]
    double min_clearance{2.0};          // P18-08: stage distance needed to ignite (UNRESOLVED) [m]
    double ignition_max_q{1000.0};      // P18-08: dynamic pressure allowed at ignition (UNRESOLVED) [Pa]
    double max_ignition_wait{10.0};     // P18-08: after the planned time, then the flight fails [s]
    void validate() const;
};

struct Options {
    double rtol{1e-10};
    double atol{1e-6};
    double sample{1.0};      // event bracketing, peak sampling and log interval [s]
    double max_steps_per_second{200'000.0};  // P18-10: per interval ceil(limit * dt), at least 3
    double tolerance_scale{1.0};  // multiplies the AV-1 insertion tolerances (L5 sensitivity tests)
    // Model switches (P18-06 L4): for analytical tests ONLY. Every scenario has them all on; the
    // CLI refuses to turn one off without --test-model.
    bool gravity{true};
    bool j2{true};
    bool atmosphere{true};
    bool earth_rotation{true};
    // Kick-angle search (P18-03): grid kick_min : kick_step : kick_max (each kick warm-started from
    // the last converged one), then continuation (a kick whose guidance failed is retried from a
    // converged neighbour, up then down, until nothing changes), then golden section to kick_tol
    // around the best feasible grid point. Deterministic.
    double kick_min{1.0};
    double kick_max{10.0};
    double kick_step{0.5};
    double kick_tol{1e-4};
    void validate() const;
    [[nodiscard]] bool full_model() const { return gravity && j2 && atmosphere && earth_rotation; }
};

struct Steering {
    double kick_deg{3.0};
    double a{0.4};
    double b{-1.3e-3};
    double psi{0.0};       // rad
    double t_cut{300.0};   // s after spacecraft ignition
};

using Y = std::array<double, 11>;  // r, v, m, ideal dv, gravity, drag, steering losses

enum class Phase { Vertical, PitchOver, GravityTurn, Coast, IgnitionWait, Spacecraft, Landing };
[[nodiscard]] const char* to_string(Phase p);
// P18-10: the ascent ground-contact rule applies in this phase (not before arming, i.e. during the
// vertical rise from the pad, and never in an intentional landing phase).
[[nodiscard]] bool ground_rule_applies(Phase p);

// P18-10: why a flight ended (exactly one per flight).
enum class Termination {
    None,
    Cutoff,
    GroundImpact,
    StepLimitExceeded,
    PropellantDepleted,
    IgnitionConditionsNotMet,
    PhaseEventNotReached,
    IntegrationFailed,  // an integrator failure other than the step limit (not expected)
    InvalidInput,
};
[[nodiscard]] const char* to_string(Termination t);  // e.g. "GROUND_IMPACT"


struct Sample {
    double t{0.0};
    Phase phase{Phase::Vertical};
    double altitude{0.0};      // geodetic [m]
    double speed{0.0};         // inertial [m/s]
    double air_speed{0.0};     // |v_rel| [m/s]
    double fpa_deg{0.0};       // inertial flight-path angle
    double mass{0.0};
    double throttle{0.0};
    double thrust{0.0};        // N
    double accel_g{0.0};       // thrust acceleration / g0
    double dynamic_pressure{0.0};
    double mach{0.0};
    double isp{0.0};
};

struct Flight {
    bool ok{false};            // flown to cutoff (constraints are judged separately: violations)
    std::string error;
    // Termination record (P18-10).
    Termination termination{Termination::None};
    Phase termination_phase{Phase::Vertical};
    double termination_time{0.0};
    Y termination_state{};
    double termination_height{0.0};   // geodetic height of the CoM [m]
    long steps{0};                    // accepted integration steps, whole flight (all integrations)
    long rejected{0};
    long evaluations{0};              // right-hand-side calls
    double t_vertical{0.0};    // end of vertical rise
    double t_pitchover{0.0};   // start of gravity turn
    double t_burnout{0.0};     // MECO: booster ascent propellant used
    double t_separation{0.0};
    double t_planned_ignition{0.0};
    double t_ignition{0.0};    // spacecraft ignition (when its conditions were met)
    double t_cutoff{0.0};
    double clearance_at_ignition{0.0};  // distance between the stages [m]
    double q_at_ignition{0.0};
    Y y_burnout{};
    Y y_pre_separation{};      // the stack just before separation (MECO + separation_delay)
    Y y_separation{};          // spacecraft just after separation (impulse applied)
    Y y_booster_separation{};  // booster just after separation
    Y y_ignition{};
    Y y_booster_ignition{};    // booster at spacecraft ignition
    Y y_cutoff{};
    double max_q{0.0};          // refined between samples by golden-section search
    double max_q_time{0.0};
    double max_q_mach{0.0};
    double max_accel_g{0.0};    // largest thrust acceleration: samples and events, refined between samples
    double min_throttle{1.0};   // smallest throttle used while thrusting
    std::vector<std::string> violations;  // constraints not met (empty: all met)
    std::vector<Sample> log;    // every opt.sample s and at the phase changes (if requested)

    [[nodiscard]] double ideal_dv() const { return y_cutoff[7]; }
    [[nodiscard]] double gravity_loss() const { return y_cutoff[8]; }
    [[nodiscard]] double drag_loss() const { return y_cutoff[9]; }
    [[nodiscard]] double steering_loss() const { return y_cutoff[10]; }
};

// Launch azimuth from north (rad), relative to the rotating Earth (P18-03).
[[nodiscard]] double launch_azimuth(const Mission& m, const Options& opt = {});

// The pad state (ECI at t = 0).
[[nodiscard]] Y pad_state(const Vehicle& v, const Mission& m, const Options& opt = {});

// Analysis and test helper (P18-06 L4): fly from (t0, y0) to t1 with thrust (at the stage's
// rated flow mdot, the throttle law of the vehicle) along a FIXED inertial direction u (unit), or
// coasting when mdot = 0. Same equations as the flight. Throws std::runtime_error if the
// integration fails.
[[nodiscard]] Y fly_fixed(const Vehicle& v, const Options& opt, const StageSpec& stage, double mdot,
                          const core::Vec3& u, const Y& y0, double t0, double t1);

[[nodiscard]] Flight fly(const Vehicle& v, const Mission& m, const Steering& s, const Options& opt,
                         bool keep_log = false);
// The same flight in two parts: the booster to spacecraft ignition (phases 1 to 5), and the
// spacecraft from there. The ship part's samples are only added when keep_log is true.
[[nodiscard]] Flight fly_booster(const Vehicle& v, const Mission& m, double kick_deg, const Options& opt,
                                 bool keep_log = false);
[[nodiscard]] Flight fly_spacecraft(const Vehicle& v, const Mission& m, const Steering& s, const Options& opt,
                                    const Flight& booster, bool keep_log = false);

// Cutoff errors: radius - target [km], flight-path angle [deg], speed - circular [m/s],
// inclination - target [deg].
[[nodiscard]] std::array<double, 4> orbit_errors(const Y& y, const Mission& m);
// AV-1 insertion tolerances (provisional; times Options::tolerance_scale), in the units of
// orbit_errors: radius 0.1 m, flight-path angle 1e-6 deg, speed 1e-4 m/s, inclination 1e-6 deg.
inline constexpr std::array<double, 4> kInsertionTolerance{1e-4, 1e-6, 1e-4, 1e-6};

// Spacecraft propellant left at cutoff minus its reserve [kg] (negative: not enough).
[[nodiscard]] double margin(const Vehicle& v, const Y& y_cutoff);

struct Candidate {
    double kick_deg{0.0};
    bool converged{false};   // the guidance reached the target orbit (AV-1 tolerances)
    bool feasible{false};    // converged, no violation, margin >= 0
    double margin{0.0};      // valid when converged
    std::string reason;      // why not feasible (empty when feasible)
};

struct Solution {
    bool ok{false};          // a feasible trajectory was found
    std::string error;
    Steering steering;
    Flight flight;
    std::array<double, 4> errors{};
    double margin{0.0};
    int kick_evaluations{0};
    std::vector<Candidate> candidates;  // every kick tried, in order, with its outcome
    std::string warning;     // e.g. the best kick is on the edge of the searched range
};

// First guess for the spacecraft steering: pitch 24 deg falling, no yaw, burn time 95 % of the
// ascent propellant at full flow.
[[nodiscard]] Steering first_guess(const Vehicle& v);

// Solve the spacecraft guidance for a fixed kick angle (Newton from `guess`). ok means the
// guidance converged; feasibility is in candidates.front() and flight.violations.
[[nodiscard]] Solution solve_for_kick(const Vehicle& v, const Mission& m, const Options& opt,
                                      const Steering& guess);

// Kick angle maximising the margin among feasible trajectories (P18-03), searched as in Options.
[[nodiscard]] Solution solve(const Vehicle& v, const Mission& m, const Options& opt);

// Exit gates (P18-06, specification section 2).
struct Gate {
    std::string id;
    bool pass{false};
    std::string detail;
};
// One AV-2 constraint (C1 to C8): measured value, limit, and whether it applies and holds.
struct ConstraintCheck {
    std::string id;          // "C1" ...
    std::string name;
    bool applicable{true};
    bool pass{false};
    double measured{0.0};
    double limit{0.0};
    std::string detail;
};
struct GateReport {
    std::array<Gate, 3> gates;
    std::vector<ConstraintCheck> constraints;
    std::string allowance;          // AV-3 finding against the sizing allowance: WITHIN, EXCEEDS, NOT_GIVEN
    double allowance_ratio{0.0};    // flown losses / allowance
    double perigee_altitude{0.0};   // osculating two-body, above the equatorial radius [m] (reported)
    double apogee_altitude{0.0};
};
// sizing_losses: the sizing's allowance (S-04) for the AV-3 comparison; NaN: not given.
[[nodiscard]] GateReport evaluate_gates(const Vehicle& v, const Mission& m, const Solution& s, double sizing_losses,
                                        const Options& opt = {});

// P18-11: the effective configuration as canonical text (sorted key=value lines, values "%.17g",
// booleans 1/0) and its SHA-256 (hex).
[[nodiscard]] std::string canonical_configuration(const Vehicle& v, const Mission& m, const Options& opt);
[[nodiscard]] std::string configuration_sha256(const Vehicle& v, const Mission& m, const Options& opt);

}  // namespace vtvl::orbit::ascent
