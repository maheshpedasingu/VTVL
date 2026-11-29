// booster6dof_guided.hpp - Phase RB increment RB-c: the guided 6-DoF booster return with an
// aerodynamic glide (docs/specs/RB_6DOF_BOOSTER_RECOVERY.md RB-06; decision RB-c-1, 2026-11-28).
//
// Closed loop on the 6-DoF state (the guidance reads the rigid body's own position, velocity, attitude
// and mass; the attitude controller of RB-b flies every command):
//   0. (launch site only) flip and boostback: the approved 3-DoF commands from the separation state,
//      tracked by the controller, up to the end of the boostback;
//   1. Coast, engines first (attitude along -v_air);
//   2. Entry burn (P19-02 objectives): below the entry interface, if the predicted ballistic peak q or
//      heating exceeds its limit, burn retrograde with the entry engines (ignition once the attitude is
//      within the flip tolerance) until both predicted peaks are within the limits. The landing reserve
//      (from the approved 3-DoF planner, every reserve_update seconds) is never used: reaching it ends
//      the burn as INFEASIBLE and the flight continues for analysis;
//   3. Glide (RB-c-1): every glide update, Newton predictor-corrector on the angle of attack (two
//      components: in the vertical plane of the air velocity and across it) to null the predicted ground
//      impact miss at the recovery site; capped at alpha_max and at trim_fraction of the angle the fins
//      can trim; the predictor is a point mass with gravity (J2), drag (CA) and lift (CN_alpha alpha);
//   4. Landing ignition: from the approved 3-DoF planner (start phase Descent) run from the 6-DoF state at
//      each glide update; the glide stops at ignition;
//   5. Landing burn: the approved P19-05 ZEM/ZEV law on the 6-DoF state to the approach gate; the thrust
//      direction turns at most turn_rate; the gate criteria are evaluated at the planned gate time.
// Events (depletion, ground) are found at the control period (0.02 s).
// Feasible (P21 test, unchanged): GATE_REACHED and the entry burn COMPLETE or NOT_NEEDED; the flown peak
// q and heating are reported against the limits as well.
#pragma once

#include <string>
#include <vector>

#include "orbit/booster6dof.hpp"
#include "orbit/recovery.hpp"

namespace vtvl::orbit::recovery6 {

struct Glide {                   // RB-c-1 (UNRESOLVED placeholders)
    double alpha_max_deg{10.0};
    double trim_fraction{0.9};   // of the fin trim limit
    double update_s{1.0};        // guidance update (predictor-corrector and ignition planning)
    double predictor_step_s{0.25};
    double probe_deg{1.0};       // finite-difference step of the Newton correction
    bool enabled{true};          // false: no glide (zero angle of attack), for comparison
    void validate() const;
};

struct GuidedResult {
    recovery::Outcome outcome{recovery::Outcome::None};
    std::string reason;
    std::string entry_status{"NOT_FLOWN"};   // NOT_NEEDED | COMPLETE | INFEASIBLE | DEPLETED | NOT_FLOWN
    double t_end{0.0};
    X x_end{};
    std::vector<recovery::GateCheck> gate;
    double propellant_start{0.0};
    double propellant_left{0.0};
    double entry_propellant{0.0};
    double peak_q{0.0};
    double peak_heat{0.0};
    double landing_ignition{0.0};
    double glide_start{0.0};
    double max_alpha_cmd_deg{0.0};
    double alpha_cap_min_deg{0.0};           // the smallest cap applied (fin trim)
    double miss_at_ignition_m{0.0};          // predicted ground-impact miss at the landing ignition
    double impact_distance_m{0.0};           // from the site, when the flight ends on the ground
    long planner_calls{0};
    ControlStats control;
    std::vector<Sample> samples;             // every guidance period
    [[nodiscard]] bool feasible() const;
};

[[nodiscard]] GuidedResult fly_guided(const recovery::Booster& b, const Body& body, const Actuation& act, const Glide& glide,
                                      const recovery::Site& site, const recovery::GateTolerance& tol, const recovery::Limits& lim,
                                      const recovery::Guidance& g, const recovery::Options& o, double t0, const recovery::Y& y0,
                                      bool launch_site);

}  // namespace vtvl::orbit::recovery6
