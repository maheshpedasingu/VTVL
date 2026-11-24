// ascent.hpp - ascent of the sized two-stage vehicle to orbit (Phase 18; decisions E3, S-06,
// S-07, P17-01 as changed, P18-01 to P18-06; MATHEMATICAL_MODEL section 35).
//
// Point mass (3 degrees of freedom) in the Earth-centred inertial frame (ECI; equal to ECEF at
// t = 0, the Earth turning at omega_E about z). State y = (r, v, m, and four loss integrals):
//
//   r'' = g_J2(r) + (F/m) u - rho |v_rel| v_rel Cd(M) A / (2 m),   v_rel = v - omega_E z x r
//   m'  = -throttle mdot_max
//   F   = throttle mdot_max g0 Isp(p),   Isp(p) = Isp_vac - (Isp_vac - Isp_SL) p / 101325 Pa
//
// p, rho and the speed of sound (for the Mach number M) are U.S. Standard Atmosphere 1976 at
// the geodetic altitude, vacuum above 86 km. Isp(p) is the fixed-nozzle relation of P17-01
// (thrust F_vac - p A_e at constant mass flow); flow separation is not modelled.
//
// Thrust (S-06): the booster's maximum mass flow gives a thrust-to-weight of 1.4 at liftoff at
// sea-level Isp; the spacecraft's gives 0.9 at ignition at vacuum Isp. The throttle is 1 unless
// F/m would exceed the acceleration limit (4 g0): then F/m is held at the limit (no minimum
// throttle is modelled).
//
// Drag (S-07, LABELLED PLACEHOLDER until a shape is defined): Cd(M) piecewise linear in Mach
// from a table (constant 0.5 by default), reference area of a 9 m diameter.
//
// Guidance (P18-02, P18-03):
//   1. vertical rise along the pad's geodetic vertical until |v_rel| = 50 m/s;
//   2. pitch-over: thrust held at the kick angle from the pad vertical, toward the launch
//      azimuth, until v_rel is the kick angle from the pad vertical;
//   3. gravity turn: thrust along v_rel until the booster has used its ascent propellant (its
//      mass is down to its dry mass plus its return reserve);
//   4. staging: the booster separates; 3 s coast;
//   5. spacecraft: linear-tangent pitch, tan(theta) = a + b tau (tau since ignition), above the
//      local horizontal of the instantaneous orbit plane (normal r x v), with a constant yaw psi
//      out of it; cutoff at tau = t_cut.
// `solve` finds (a, b, psi, t_cut) by Newton so the cutoff state is circular at the target
// radius and inclination, and the kick angle that leaves the spacecraft the most propellant.
//
// Losses (integrated along the inertial velocity direction v_hat):
//   gravity  int -g.v_hat dt,  drag  int -a_drag.v_hat dt,  steering  int (F/m)(1 - u.v_hat) dt,
// so int F/m dt - (gravity + drag + steering) = |v_final| - |v_initial| exactly. |v_initial| is
// the pad's speed omega_E rho_pad, so the total is directly the "losses" term of the sizing
// (S-04).
#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

#include "orbit/constants.hpp"

namespace vtvl::orbit::ascent {

inline constexpr double kG0 = 9.80665;
inline constexpr double kSeaLevelPressure = 101325.0;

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
    double booster_tw{1.4};    // S-06
    double ship_tw{0.9};       // S-06
    double max_accel_g{4.0};   // S-06
    double diameter{9.0};      // S-07 PLACEHOLDER [m]
    std::vector<std::pair<double, double>> cd_mach{{0.0, 0.5}};  // S-07 PLACEHOLDER (Mach, Cd)

    [[nodiscard]] double liftoff_mass() const;
    [[nodiscard]] double ship_stack() const;  // spacecraft with all its propellant, plus payload
    [[nodiscard]] double area() const;
    [[nodiscard]] double cd(double mach) const;
    // Throws std::invalid_argument naming the first bad value.
    void validate() const;
};

struct Mission {
    double latitude_deg{28.5};                        // geodetic, S-01
    double target_radius{earth::kRadius + 200e3};     // as in the sizing (S-01)
    double inclination_deg{28.5};
    double vertical_speed{50.0};                      // P18-02 [m/s]
    double staging_coast{3.0};                        // P18-02 [s]
};

struct Options {
    double rtol{1e-10};
    double atol{1e-6};
    double sample{1.0};  // event bracketing, peak sampling and log interval [s]
};

struct Steering {
    double kick_deg{3.0};
    double a{0.4};
    double b{-1.3e-3};
    double psi{0.0};       // rad
    double t_cut{300.0};   // s after spacecraft ignition
};

using Y = std::array<double, 11>;  // r, v, m, ideal dv, gravity, drag, steering losses

enum class Phase { Vertical, PitchOver, GravityTurn, Coast, Spacecraft };
[[nodiscard]] const char* to_string(Phase p);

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
    bool ok{false};
    std::string error;
    double t_vertical{0.0};    // end of vertical rise
    double t_pitchover{0.0};   // start of gravity turn
    double t_burnout{0.0};     // booster ascent propellant used
    double t_ignition{0.0};    // spacecraft ignition (after the coast)
    double t_cutoff{0.0};
    Y y_burnout{};
    Y y_ignition{};
    Y y_cutoff{};
    double max_q{0.0};          // refined between samples by golden-section search (booster phases)
    double max_q_time{0.0};
    double max_q_mach{0.0};
    double max_accel_g{0.0};   // largest thrust acceleration seen at the samples
    std::vector<Sample> log;   // every opt.sample s and at the phase changes (if requested)

    [[nodiscard]] double ideal_dv() const { return y_cutoff[7]; }
    [[nodiscard]] double gravity_loss() const { return y_cutoff[8]; }
    [[nodiscard]] double drag_loss() const { return y_cutoff[9]; }
    [[nodiscard]] double steering_loss() const { return y_cutoff[10]; }
};

// Launch azimuth from north (rad), relative to the rotating Earth (P18-03).
[[nodiscard]] double launch_azimuth(const Mission& m);

// The pad state (ECI at t = 0).
[[nodiscard]] Y pad_state(const Vehicle& v, const Mission& m);

[[nodiscard]] Flight fly(const Vehicle& v, const Mission& m, const Steering& s, const Options& opt,
                         bool keep_log = false);
// The same flight in two parts: the booster to spacecraft ignition (phases 1 to 4), and the
// spacecraft from there. The ship part's samples are only added when keep_log is true.
[[nodiscard]] Flight fly_booster(const Vehicle& v, const Mission& m, double kick_deg, const Options& opt,
                                 bool keep_log = false);
[[nodiscard]] Flight fly_spacecraft(const Vehicle& v, const Mission& m, const Steering& s, const Options& opt,
                                    const Flight& booster, bool keep_log = false);

// Cutoff errors: radius - target [km], flight-path angle [deg], speed - circular [m/s],
// inclination - target [deg].
[[nodiscard]] std::array<double, 4> orbit_errors(const Y& y, const Mission& m);

// Spacecraft propellant left at cutoff minus its reserve [kg] (negative: not enough).
[[nodiscard]] double margin(const Vehicle& v, const Y& y_cutoff);

struct Solution {
    bool ok{false};
    std::string error;
    Steering steering;
    Flight flight;
    std::array<double, 4> errors{};
    double margin{0.0};
    int kick_evaluations{0};
};

// First guess for the spacecraft steering: pitch 24 deg falling, no yaw, burn time 95 % of the
// ascent propellant at full flow.
[[nodiscard]] Steering first_guess(const Vehicle& v);

// Solve the spacecraft guidance for a fixed kick angle (Newton from `guess`).
[[nodiscard]] Solution solve_for_kick(const Vehicle& v, const Mission& m, const Options& opt,
                                      const Steering& guess);

// Kick angle maximising the margin (grid 1 to 6 deg in 0.5 deg steps, then golden-section to
// 1e-4 deg), with the spacecraft guidance solved at each.
[[nodiscard]] Solution solve(const Vehicle& v, const Mission& m, const Options& opt);

}  // namespace vtvl::orbit::ascent
