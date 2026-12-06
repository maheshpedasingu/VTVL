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
//   5'. DC-3a stage 2 (docs/specs/DC3A_STAGE2_PLAN_TRACKING.md, S2-01/S2-02; off unless a LandingPlan is
//      given): the glide flies unchanged to the plan's first time, then the landing burn tracks the plan
//      (track(), every control period) to its last time, where the gate is checked.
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
    bool log{false};             // DC-3 glide study: record every update in GuidedResult::glide_log (diagnostic)
    // G-A1 (adopted 2026-12-06, docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md): the predictor applies the 6-DoF body force
    // law itself (axial force along the tilted body axis plus the normal force), so its side force is
    // qS (CNa a cos a - CA sin a), not qS CNa a, and its drag qS (CA cos a + CNa a sin a), not qS CA; and the grid-fin
    // force that trims the normal force's moment, -N (x_cp - x_cg) / (x_fin - x_cg). false: RB-c's predictor.
    bool body_force_predictor{true};
    // G-A2 (adopted 2026-12-06): throughout the guided flight the attitude controller cancels the modelled aerodynamic
    // moment (Actuation::aero_feedforward), so the vehicle flies the commanded angle. false: RB-c's controller (the
    // Actuation's own setting).
    bool aero_feedforward{true};
    void validate() const;
};

// DC-3a stage 2c (docs/specs/DC3A_STAGE2C_ENTRY_AIM.md, S2c-01/02, S2c-A1; off unless given): during the entry
// burn the thrust is the retrograde direction tilted toward the velocity change that cancels the impact miss
// predicted with the rest of the burn flown retrograde to its stop condition, then the coast; over tau_s, at most
// cap_deg. UNRESOLVED placeholders.
struct EntryAim {
    double tau_s{3.0};
    double cap_deg{3.0};
    double probe_mps{1.0};   // finite-difference velocity step of the miss sensitivity
    double burn_step_s{0.1}; // S2c-A1: the predictor flies the rest of the burn with this step,
    double check_s{0.5};     //   testing the entry's stop condition this often
    void validate() const;
};
struct EntryAimCommand {
    core::Vec3 u;            // thrust direction (unit)
    double tilt_deg{0.0};
};
// S2c-02, given the predicted miss (east, north), its sensitivity J (2x2, metres per m/s along the lift axes d and
// c), the retrograde direction, the axes, and the thrust acceleration.
[[nodiscard]] EntryAimCommand entry_aim_command(const EntryAim& a, double miss_e, double miss_n, const double J[2][2],
                                                const core::Vec3& retro, const core::Vec3& d, const core::Vec3& c,
                                                double thrust_accel);

// DC-3a stage 2 (S2-01): a planned landing burn (from python/vtvl/landing_opt.py), ECI, linear between nodes.
struct LandingPlan {
    std::vector<double> t;
    std::vector<core::Vec3> r, v, F;   // position, velocity [ECI], thrust [N]
    std::vector<double> m;
    double wp{0.5};                    // S2-02 position-loop frequency [rad/s] (UNRESOLVED); 0: no feedback
    double zeta{0.8};                  // S2-02 damping (UNRESOLVED)
    double cone_deg{30.0};             // flown thrust cone about the gate's vertical (DC3a-03 placeholder)
    struct Point {
        core::Vec3 r, v, F;
        double m{0.0};
    };
    [[nodiscard]] bool empty() const { return t.empty(); }
    [[nodiscard]] Point at(double time) const;   // held at the ends
    void validate() const;
};
// One CSV row per node: t,x,y,z,vx,vy,vz,m,Fx,Fy,Fz (header line first).
[[nodiscard]] LandingPlan read_landing_plan(const std::string& path);

struct PlanCommand {
    core::Vec3 u;          // thrust direction to command (unit, ECI)
    double accel{0.0};     // commanded thrust acceleration [m/s^2]
    bool cone_limited{false};
    double position_error{0.0}, velocity_error{0.0};
};
// S2-02: a = F_plan/m_plan + wp^2 (r_plan - r) + 2 zeta wp (v_plan - v); its direction limited to the cone about
// `up`, then turned from u_prev by at most max_turn [rad]. The errors are taken at t; the feed-forward F/m at t_ff
// (the middle of the held control period, so the zero-order hold is centred on the plan).
[[nodiscard]] PlanCommand track(const LandingPlan& p, double t, double t_ff, const core::Vec3& r, const core::Vec3& v,
                                const core::Vec3& up, const core::Vec3& u_prev, double max_turn);

struct PlanFlight {        // S2-06 (c)/(d): the plan flown in Ideal mode (attitude = command)
    double t_end{0.0};
    X x_end{};
    std::vector<recovery::GateCheck> gate;
    double max_position_error{0.0}, max_velocity_error{0.0};
};
[[nodiscard]] PlanFlight fly_plan_ideal(const recovery::Booster& b, const Body& body, const recovery::Environment& env,
                                        const recovery::Site& site, const recovery::GateTolerance& tol, const LandingPlan& plan,
                                        const recovery::Y& y0, double h);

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
    bool plan_used{false};                   // DC-3a stage 2
    double plan_start_position_error{0.0};   // |r - r_plan| at the plan's first time [m]
    double plan_start_velocity_error{0.0};
    double plan_max_position_error{0.0};     // during the tracked burn
    double plan_max_velocity_error{0.0};
    double plan_cone_limited_s{0.0};
    double plan_max_turn_cmd_deg_s{0.0};
    bool entry_aim_used{false};              // DC-3a stage 2c
    double entry_aim_max_tilt_deg{0.0};
    double entry_miss_start_m{0.0};          // predicted ballistic miss when the entry burn starts and ends
    double entry_miss_end_m{0.0};
    ControlStats control;
    std::vector<Sample> samples;             // every guidance period
    struct GlideUpdate {                     // DC-3 glide study (diagnostic): one row per glide update
        double t{0.0}, h{0.0}, v_air{0.0}, qbar{0.0}, cap_deg{0.0};
        double alpha_flown_deg{0.0};         // crossflow angle of the 6-DoF body at the update
        double ad_deg{0.0}, ac_deg{0.0};     // the command after the update
        double miss_e{0.0}, miss_n{0.0};     // predicted miss with the command before the update
        double miss_e_new{0.0}, miss_n_new{0.0};   // predicted miss with the new command
    };
    std::vector<GlideUpdate> glide_log;
    [[nodiscard]] bool feasible() const;
};

[[nodiscard]] GuidedResult fly_guided(const recovery::Booster& b, const Body& body, const Actuation& act, const Glide& glide,
                                      const recovery::Site& site, const recovery::GateTolerance& tol, const recovery::Limits& lim,
                                      const recovery::Guidance& g, const recovery::Options& o, double t0, const recovery::Y& y0,
                                      bool launch_site, const LandingPlan* plan = nullptr,
                                      const EntryAim* aim = nullptr);

}  // namespace vtvl::orbit::recovery6
