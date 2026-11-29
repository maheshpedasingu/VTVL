// entry_guidance.hpp - entry guidance by bank-angle modulation (Phase 16; decision H6;
// requirement ENT-02, verification ENT-V2).
//
// Numerical predictor-corrector. Every `period` seconds:
//   predictor  fly the rest of the entry, to the end of entry guidance (25 km), with the
//              guidance's own MODEL of the vehicle and atmosphere, at a constant bank magnitude
//              |sigma| and the current bank sign;
//   corrector  find |sigma| (as c = cos|sigma| in [-1, 1]) that brings the predicted end point to
//              the target's downrange distance: secant from the last solution, bisection as
//              fallback; a prediction that skips out counts as far too long;
//   limits     if the predicted peak deceleration exceeds limit_fraction x max_g, or the predicted
//              peak heat flux exceeds max_heat_flux, raise the lift (larger c) until both hold:
//              the limits come before the range.
// Lateral: bank reversals. With psi the heading error (azimuth to the target minus the heading of
// the air-relative velocity, positive to the right), the bank sign is reversed when |psi| exceeds
//   psi_max(V) = deadband_low + (deadband_high - deadband_low) (V / V_entry)
// and the lift points away from the target.
// Actuation: the bank follows the command at bank_rate, held constant over each 0.5 s step of the
// truth simulation (so a logged flight can be replayed exactly). Reversals turn through lift up.
// Density estimate: each cycle with sensed deceleration above 0.05 g, the ratio of the sensed
// aerodynamic acceleration (what an accelerometer measures) to the model's at the same state is
// low-pass filtered, K <- K + gain (ratio - K), and scales the predictor's density. It absorbs
// density and drag-coefficient errors together.
// Truth: the same 3-DoF model as entry.hpp, with its own (possibly dispersed) vehicle and
// atmosphere; the guidance sees them only through the sensed deceleration.
#pragma once

#include <cstdint>
#include <vector>

#include "orbit/entry.hpp"

namespace vtvl::orbit::entry {

struct GroundTarget {
    double lat{0.0};  // geodetic latitude [rad]
    double lon{0.0};  // longitude (Earth-fixed) [rad]
};

// A target on the ground `range` metres along the initial ground track of s0 (ECI, at Earth
// rotation angle theta0).
[[nodiscard]] GroundTarget target_downrange(const State& s0, double theta0, double range);

struct GuidanceParams {
    Vehicle model{};             // the guidance's model of the vehicle (nominal)
    Options model_options{};     // and of the atmosphere (nominal)
    Limits limits{};
    double limit_fraction{0.95};       // margin on the deceleration limit
    double max_heat_flux{4.0e6};       // PLACEHOLDER (P16): W/m^2 at the 1 m nose radius
    double period{2.0};                // guidance cycle [s]
    double bank_rate_deg{15.0};        // actuation rate limit [deg/s]
    double deadband_high_deg{4.0};     // heading-error deadband at entry speed
    double deadband_low_deg{0.5};      // ... and at zero speed
    double predictor_sample{4.0};      // load sampling inside the predictor [s]
    double predictor_rtol{1e-6};
    double density_gain{0.3};          // filter gain of the density estimate per cycle (0: off)
};

struct LogRow {
    double t;
    double bank;     // actual bank over the step that starts at t [rad]
    double command;  // commanded bank [rad]
    double g;        // sensed deceleration [g0]
    double altitude;
    double speed;    // air-relative
    core::Vec3 r{};          // inertial position at t [m] (for plots and the preview)
    core::Vec3 v{};          // inertial velocity at t [m/s]
    double heat_flux{0.0};   // Sutton-Graves indicator at t [W/m^2], as in the peak
};

struct GuidedResult {
    bool reached{false};          // reached the end of entry guidance (25 km)
    Outcome outcome{Outcome::TimeLimit};
    double peak_g{0.0};
    double peak_heat_flux{0.0};
    double heat_load{0.0};
    double downrange_miss{0.0};   // + long, - short [m]
    double crossrange_miss{0.0};  // + right of the target line [m]
    double miss{0.0};             // great-circle distance from the target [m]
    int reversals{0};
    int predictions{0};
    double density_estimate{1.0};  // the filtered ratio K at the end
    double duration{0.0};
    State final_state;
    std::vector<LogRow> log;
};

[[nodiscard]] GuidedResult fly_guided(const State& s0, double theta0, const GroundTarget& target,
                                      const GuidanceParams& gp, const Vehicle& truth_vehicle,
                                      const Options& truth_options);

// ENT-V2 campaign: dispersed truth, nominal guidance model. All dispersions are LABELLED
// PLACEHOLDERS (P16) until the vehicle and its uncertainties are defined.
struct Dispersions {
    double fpa_deg{0.25};         // entry flight-path angle: nominal +- this (uniform)
    double density{0.15};         // density scale: 1 +- this (uniform)
    double lift_to_drag{0.05};    // L/D scale: 1 +- this (uniform)
    double ballistic{0.05};       // ballistic coefficient scale: 1 +- this (uniform)
};

struct CampaignRun {
    double fpa_deg, density_scale, ld_scale, beta_scale;
    GuidedResult result;
};

// n runs from `reference` (ECI at theta0) with its flight-path angle set to nominal_fpa_deg +-
// dispersion, to the target `range` downrange of the nominal entry. Deterministic for a seed.
[[nodiscard]] std::vector<CampaignRun> campaign(const State& reference, double theta0, double nominal_fpa_deg,
                                                double range, int n, std::uint64_t seed,
                                                const Dispersions& d = {}, const GuidanceParams& gp = {});

}  // namespace vtvl::orbit::entry
