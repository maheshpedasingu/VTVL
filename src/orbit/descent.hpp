// descent.hpp - the spacecraft's terminal descent from the end of entry guidance to the approach gate
// (DC-6c; docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-05, DC6-07; approved 2026-11-30).
// ANALYSIS, HYPOTHETICAL VEHICLE (E3). Every value is an UNRESOLVED placeholder.
//
// Point mass in the Earth-centred inertial frame, state y = (r, v, m, ideal dv), t = 0 at the hand-over (25 km):
//   r'' = g_J2(r) + (F/m) b - rho |v_rel| v_rel Cd A(alpha) / (2 m),   v_rel = v - omega_E z x r
//   m'  = -F / (g0 Isp(p)),   F = tau F_max Isp(p) / Isp_SL (the 1.4 MN is rated at sea level)
// ECEF = rotate_z(ECI, -(theta0 + omega_E t)); theta0 is the Earth rotation angle at the hand-over.
// The body axis b (unit, toward the nose; the engines push along +b) sets the drag area:
//   A(alpha) = L D |sin alpha| + (pi D^2 / 4) |cos alpha|,  alpha = angle between b and v_rel
// (a cross-flow placeholder, our modelling choice: L D broadside, as DC6-05, and the base area engines first).
// Throttle tau = clamp(a_cmd m / F_avail, tau_min, tau_max). Attitude: b is turned at most turn_rate per
// guidance step toward its command (the flip's 20 deg/s limit, as the booster's B1a). Lift, attitude dynamics,
// flip aerodynamics and propellant settling are not modelled (DC-6 section 5).
//
// Phases (DC6-05):
//   Fall: belly-first (alpha = 90 deg, area L D), no lift, no thrust, until the geodetic height reaches the
//         flip height (1,500 m above the tower base, which is on the ellipsoid).
//   Flip: b turns toward -v_rel (engines down) at the rate limit; the engines run at minimum throttle; it ends
//         when b is within flip_tolerance of -v_rel.
//   Burn: ZEM/ZEV to the approach gate in the tower frame, the recovery's law (recovery.cpp fly_landing): the
//         gate 200 m above the tower base (S-08), velocity 0 relative to the ground. Its time to go is chosen
//         by a prediction search (every tgo_step from tgo_min to tgo_max, each flown): the feasible one that
//         leaves the most propellant. The recovery's own rule (ground speed / planned deceleration) does not
//         include the divert, so it is not used. The burn starts at the end of the flip.
// Gate (S-08 box): horizontal position <= 5 m, |vertical position| <= 5 m, horizontal speed <= 2 m/s,
// |vertical speed| <= 5 m/s, at the end of the burn; propellant >= 0 (DC6-07).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "core/vec3.hpp"

namespace vtvl::orbit::descent {

inline constexpr double kG0 = 9.80665;
using Y = std::array<double, 8>;   // r, v (ECI), mass, ideal dv

struct Vehicle {                       // DC6-05 / DC-1's spacecraft values (UNRESOLVED)
    double dry{53814.672629};          // kg (expansion_sized.toml)
    double isp_sl{330.0};
    double isp_vac{375.0};
    double max_thrust{1.4e6};          // N, at sea level (DC-1 capture_spacecraft.toml)
    double throttle_min{0.35};
    double throttle_max{1.0};
    double length{52.0};
    double diameter{9.0};
    double cd{1.0};                    // DC6-05
    double turn_rate_deg{20.0};        // DC6-05 (B1a's limit)
    [[nodiscard]] double area(double sin_alpha, double cos_alpha) const;
    void validate() const;
};

struct Site {                          // the tower base on the ellipsoid; gate above it (S-08)
    double lat_deg{28.5};
    double lon_deg{0.0};
    double gate_height{200.0};
    double gate_east{0.0};             // DC-6d: the gate's horizontal offset from the base (m, tower frame), so it can
    double gate_north{0.0};            // be DC-1's gate on the catch axis (12 m from the column)
    core::Vec3 gate_velocity;          // the burn's target velocity at the gate, ground-relative (east, north, up);
                                       // 0 (the default): at rest, as the recovery's ZEM/ZEV
    void validate() const;
};

struct Tolerance {                     // S-08 gate box (UNRESOLVED)
    double horizontal_position{5.0};
    double vertical_position{5.0};
    double horizontal_speed{2.0};
    double vertical_speed{5.0};
    double max_tilt_deg{180.0};        // propellant study after DC-6d (SENSITIVITY): the body axis from vertical at the end of
                                       // the burn; 180 (the default) leaves it out of the gate checks
};

// The capture hand-over study after DC-6e (2026-12-03; answer "Add a final upright segment (Recommended)"), a
// SENSITIVITY until approved: the landing burn aims `height` above the gate (same law, same box there), then a settle
// segment flies ZEM/ZEV to the gate itself at rest with the thrust kept within `max_tilt_deg` of vertical, its time to
// go searched like the burn's (the most propellant kept among those ending inside `tol`, which includes a tilt check).
// height 0 (the default): no settle segment, the burn ends at the gate as before. Values UNRESOLVED.
struct Settle {
    double height{0.0};                // m above the gate; 0: off
    double max_tilt_deg{5.0};
    double tol_horizontal_position{1.0};
    double tol_vertical_position{1.0};
    double tol_horizontal_speed{0.5};
    double tol_vertical_speed{1.0};
    double tol_tilt_deg{5.0};
    double tgo_min{2.0};
    double tgo_max{60.0};
    double tgo_step{0.5};
    double tgo_floor_s{0.0};           // the settle law's least time to go (0: off; the settle-miss study of 2026-12-03)
    bool upright_first{false};         // turn upright at minimum throttle before the settle law (the settle study, 2026-12-03)
    // the settle law also ends with the thrust vertical (its total acceleration zero at the gate): the terminal-
    // acceleration form of the law, a = 12 ZEM/tgo^2 - 6 ZEV/tgo - g (the catch-rate study of 2026-12-05; off: ZEM/ZEV)
    bool terminal_vertical{false};
    [[nodiscard]] bool on() const { return height > 0.0; }
};

struct Plan {
    double flip_height{1500.0};        // DC6-05 (UNRESOLVED)
    double flip_tolerance_deg{1.0};    // as the recovery (P19-03)
    double dt{0.1};                    // guidance step [s]
    double fall_step{1.0};             // fall segments [s] (attitude fixed: belly-first)
    double tgo_min{1.0};
    double tgo_max{120.0};
    double tgo_step{0.5};
    double burn_tgo_floor_s{0.0};      // the burn law's least time to go (0: off, as DC-6c; the settle-miss study, 2026-12-03)
    bool burn_terminal_vertical{false};   // the burn law's terminal-acceleration form (Settle::terminal_vertical; the
                                          // catch-rate study of 2026-12-05): it ends with the thrust vertical
    Settle settle;                     // off by default
    void validate() const;
};

struct Options {
    double rtol{1e-9};
    double atol{1e-6};
    double max_steps_per_second{200'000.0};
};

enum class Phase { Fall, Flip, Burn, Settle };
[[nodiscard]] const char* to_string(Phase p);

enum class Outcome { None, GateReached, GateMissed, PropellantDepleted, GroundImpact };
[[nodiscard]] const char* to_string(Outcome o);

struct Segment {       // one integrated segment with a fixed command (for the independent replay)
    double t{0.0};
    double t_end{0.0};
    Phase phase{Phase::Fall};
    bool belly{true};  // area L D regardless of b (the fall)
    core::Vec3 b;      // ECI body axis
    bool engines{false};
    double accel{0.0}; // commanded thrust acceleration [m/s^2] (throttle from it; 0: the minimum)
};

struct GateCheck {
    std::string name;
    double value{0.0};
    double limit{0.0};
    double margin{0.0};
    bool pass{false};
};

struct Point {         // a state seen from the tower (tower frame: east, north, up at the base)
    double t{0.0};
    core::Vec3 pos;    // m
    core::Vec3 vel;    // ground-relative, m/s
    double height{0.0};// geodetic
};

struct Result {
    Outcome outcome{Outcome::None};
    std::string reason;
    Point start;                 // the hand-over
    Point flip_start;            // end of the fall (also the fall-only answer)
    Point flip_end;
    Point end;
    double fall_time{0.0};
    double flip_time{0.0};
    double max_turn_deg_per_step{0.0};   // the largest attitude change in one guidance step (flip and burn)
    double flip_propellant{0.0};
    double burn_tgo{0.0};
    double burn_propellant{0.0};
    double burn_ideal_dv{0.0};
    int tgo_feasible{0};                 // number of feasible times to go in the search
    Point burn_end;                      // with a settle segment: the end of the burn (the aim point above the gate)
    double settle_tgo{0.0};
    double settle_propellant{0.0};
    int settle_feasible{0};
    double mass_start{0.0};
    double mass_end{0.0};
    double propellant_left{0.0};         // mass_end - dry
    std::vector<GateCheck> gate;
    Y y_end{};
    core::Vec3 axis_end;         // the body axis at the end, tower frame (east, north, up)
    long steps{0};
    std::vector<Segment> segments;
};

// The descent from (theta0, y0) at t = 0. fall_only: stop at the flip height (the aim-point solution needs it).
[[nodiscard]] Result fly(const Vehicle& v, const Site& s, const Tolerance& tol, const Plan& p, const Options& o, double theta0,
                         const Y& y0, bool fall_only = false, bool keep_segments = false);

}  // namespace vtvl::orbit::descent
