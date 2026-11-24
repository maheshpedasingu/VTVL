// entry.hpp - atmospheric entry of the spacecraft and the entry corridor (Phase 15;
// decisions H2, H7, P15-01 to P15-03; requirement ENT-01, verification ENT-V1).
//
// Point mass with lift and drag (3 degrees of freedom), in the Earth-centred inertial frame:
//   r'' = g_G1(r) + (q / beta) ( -v_hat + (L/D) l_hat ),   q = rho |v_rel|^2 / 2,
//   v_rel = v - omega_E z x r   (the atmosphere turns with the Earth),
// beta = m / (C_D A) the ballistic coefficient, L/D the lift-to-drag ratio (both constant: trim
// at a fixed angle of attack), l_hat the lift direction: perpendicular to v_rel, rotated by the
// bank angle sigma from the local "up" side (sigma = 0 full lift up, 180 deg full lift down).
// Sensed deceleration n = |aerodynamic acceleration| / g0 (g0 = 9.80665 m/s^2).
//
// Heating indicator (H2), Sutton and Graves, NASA TR R-376 (1971), Table II: for air
//   q_dot = K sqrt(p_s / R_N) (H_s - H_w),   K = 0.1112 kg/(s m^(3/2) atm^(1/2)).
// With the hypersonic approximations p_s ~ rho V^2 (Newtonian stagnation pressure, in atm:
// / 101325) and H_s - H_w ~ V^2 / 2 (cold wall), this is q_dot = k sqrt(rho / R_N) V^3 with
//   k = K / (2 sqrt(101325)) = 1.747e-4 (SI: W s^3 / (kg^(1/2) m)),
// within 0.4 % of the 1.74e-4 often quoted. V is the air-relative speed. Heat load is the time
// integral of q_dot. Radiative heating is not modelled (H7): a stated limitation for lunar
// return, where it is no longer negligible.
//
// Atmosphere: U.S. Standard Atmosphere 1976 to 86 km (src/world/atmosphere.hpp). Above 86 km
// (deviation P15-03, until a sourced table is vendored) either vacuum, or an isothermal
// continuation rho(86 km) exp(-(z - 86 km)/H) with the scale height at 86 km. The corridor is
// computed with both and the difference reported.
#pragma once

#include <cmath>
#include <string>

#include "orbit/elements.hpp"

namespace vtvl::orbit::entry {

inline constexpr double kG0 = 9.80665;
// Sutton-Graves for air, from K = 0.1112 (TR R-376 Table II) as derived above.
inline const double kSuttonGraves = 0.1112 / (2.0 * std::sqrt(101325.0));  // = 1.7467e-4

enum class UpperAir { Vacuum, Isothermal };

// LABELLED PLACEHOLDERS (P15-02) until vehicle sizing (E3).
struct Vehicle {
    double lift_to_drag{0.3};
    double ballistic_coefficient{300.0};  // m / (C_D A) [kg/m^2]
    double nose_radius{1.0};              // effective radius for the heating indicator [m]
};

struct Limits {
    double max_g{10.0};  // sensed deceleration limit [g0] (placeholder)
};

struct Options {
    UpperAir upper_air{UpperAir::Isothermal};
    double interface_altitude{120e3};  // entry interface, geodetic [m]
    double capture_altitude{25e3};     // below this the entry is captured (terminal descent next)
    double max_time{3600.0};           // give up after this long [s]
    double sample{0.5};                // sampling of loads and heating [s]
    double rtol{1e-10};                // integration tolerance (the guidance predictor uses less)
    double density_scale{1.0};         // multiplies the density: a dispersed "true" atmosphere
    // For verification only: replace the atmosphere by rho0 exp(-z/H) (rho0 > 0 switches it on),
    // and optionally switch off the Earth's rotation and J2.
    double test_rho0{0.0};
    double test_scale_height{0.0};
    bool rotating_atmosphere{true};
    bool j2{true};
};

[[nodiscard]] double density(double altitude, const Options& opt);

enum class Outcome { Captured, SkippedOut, TimeLimit };
[[nodiscard]] const char* to_string(Outcome o);

struct Result {
    Outcome outcome{Outcome::TimeLimit};
    double peak_g{0.0};
    double peak_g_time{0.0};
    double peak_heat_flux{0.0};  // W/m^2
    double heat_load{0.0};       // J/m^2
    double min_altitude{0.0};
    double duration{0.0};
    State final_state;
};

// Fly from the entry-interface state s0 (ECI) at constant bank angle [rad].
[[nodiscard]] Result fly(const State& s0, double bank, const Vehicle& v, const Options& opt);

// Aerodynamic acceleration, density and air-relative speed at a state, for bank angle [rad].
struct Loads {
    core::Vec3 accel;
    double rho{0.0};
    double speed{0.0};
};
[[nodiscard]] Loads aero_loads(const State& s, double bank, const Vehicle& v, const Options& opt);
[[nodiscard]] core::Vec3 air_velocity(const State& s, const Options& opt);

// The reference state with its inertial flight-path angle replaced by fpa (speed, position and
// horizontal heading kept).
[[nodiscard]] State with_flight_path_angle(const State& reference, double fpa_rad);
[[nodiscard]] double flight_path_angle(const State& s);

struct Corridor {
    bool ok{false};
    std::string error;
    // Overshoot edge: lift down, skip-out boundary. Below orbital speed (LEO return) a lift-down
    // entry captures at every angle down to the shallowest searched (-0.2 deg): then there is no
    // skip-out boundary, has_skip_boundary is false and shallow_deg is -0.2.
    double shallow_deg{0.0};
    bool has_skip_boundary{true};
    double steep_deg{0.0};    // undershoot edge: lift up, peak deceleration = limit
    // The edge trajectories hold their bank for the whole flight, as the classical edges are
    // defined; they are not flyable profiles (the lift-down edge dives to high g). Guidance (H6)
    // flies inside the corridor.
    Result shallow_edge;      // the captured trajectory at the shallow edge
    Result steep_edge;        // the trajectory at the steep edge
    [[nodiscard]] double width_deg() const { return shallow_deg - steep_deg; }
    [[nodiscard]] bool contains(double fpa_deg) const { return fpa_deg >= steep_deg && fpa_deg <= shallow_deg; }
};

// Corridor for entries with the position, speed and heading of `reference` (FPA varied), to
// 1e-5 deg. Fails (ok = false) if the edges cannot be bracketed in -30 to -0.2 deg.
[[nodiscard]] Corridor corridor(const State& reference, const Vehicle& v, const Limits& lim, const Options& opt);

}  // namespace vtvl::orbit::entry
