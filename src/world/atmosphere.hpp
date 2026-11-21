// atmosphere.hpp - U.S. Standard Atmosphere 1976, 0 to 86 km (model M-5; ENV-01).
//
// The model is defined in GEOPOTENTIAL altitude H. Geometric altitude z (what
// the simulation uses) is converted first:
//     H = r0 z / (r0 + z),   r0 = 6 356 766 m
// Within layer b (base H_b, base temperature T_b, lapse L_b, base pressure P_b):
//     T = T_b + L_b (H - H_b)
//     P = P_b (T_b / T)^(g0 M0 / (R* L_b))           if L_b != 0
//     P = P_b exp(-g0 M0 (H - H_b) / (R* T_b))       if L_b == 0
//     rho = P M0 / (R* T),   a = sqrt(gamma R* T / M0)
//
// The numbers below DEFINE the model; they are not measurements, so they live
// in code, each with its source:
//   layer table (H_b, T_b, L_b, P_b): USSA-1976 Part 1 (baseline R-03); identical
//     to the 1962 standard at and below 51 km. Base pressures are checked against
//     published values in test V-07.
//   R* = 8.31432 J/(mol K): the gas constant value adopted BY USSA-1976 (it differs
//     from today's CODATA value in the 5th digit; using CODATA would not reproduce
//     the standard's tables). To confirm against R-03 Part 1.
//   M0 = 0.0289644 kg/mol, gamma = 1.40: USSA-1976.
//
// Fidelity notes:
//   * Temperature returned is the molecular-scale temperature T_M. It equals the
//     kinetic temperature below 80 km and differs by under 0.05 % from 80 to 86 km.
//   * Above 86 km this model returns vacuum (P = rho = 0). Entry scenarios need the
//     USSA-1976 upper atmosphere (expansion requirement ENV-01a), not this.
//   * Below 0 m the lowest layer is extended (valid to about -5 km).
#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace vtvl::world {

struct AtmosphereState {
    double temperature_k{0.0};
    double pressure_pa{0.0};
    double density_kg_m3{0.0};
    double speed_of_sound_m_s{0.0};
};

enum class AtmosphereModel { None, Constant, Ussa1976 };

struct AtmosphereParams {
    AtmosphereModel model{AtmosphereModel::None};
    double earth_radius_m{0.0};
    AtmosphereState constant{};  // used only by AtmosphereModel::Constant (verification cases)
};

namespace ussa1976 {
inline constexpr double kGasConstant = 8.31432;      // R* [J/(mol K)], USSA-1976 value
inline constexpr double kMolarMass = 0.0289644;      // M0 [kg/mol]
inline constexpr double kGamma = 1.40;               // ratio of specific heats
inline constexpr double kG0 = 9.80665;               // standard gravity [m/s^2]
inline constexpr double kTopGeometricM = 86000.0;    // model upper limit [m]

struct Layer {
    double base_h_m;    // geopotential altitude of layer base [m']
    double base_t_k;    // molecular-scale temperature at base [K]
    double lapse_k_m;   // dT/dH [K/m']
    double base_p_pa;   // pressure at base [Pa]
};

inline constexpr std::array<Layer, 7> kLayers{{
    {0.0, 288.15, -0.0065, 101325.0},
    {11000.0, 216.65, 0.0, 22632.06},
    {20000.0, 216.65, 0.0010, 5474.889},
    {32000.0, 228.65, 0.0028, 868.0187},
    {47000.0, 270.65, 0.0, 110.9063},
    {51000.0, 270.65, -0.0028, 66.93887},
    {71000.0, 214.65, -0.0020, 3.956420},
}};
}  // namespace ussa1976

// Geopotential altitude [m'] from geometric altitude [m].
[[nodiscard]] inline double geopotential_altitude(double z_m, double r0_m) { return r0_m * z_m / (r0_m + z_m); }

[[nodiscard]] inline AtmosphereState ussa1976_state(double z_m, double r0_m) {
    using namespace ussa1976;
    if (z_m > kTopGeometricM) {
        // Treated as vacuum. 186.87 K is the USSA-1976 kinetic temperature at 86 km,
        // used only so the speed of sound stays defined.
        constexpr double kTopTemperatureK = 186.87;
        return {kTopTemperatureK, 0.0, 0.0, std::sqrt(kGamma * kGasConstant * kTopTemperatureK / kMolarMass)};
    }
    const double h = geopotential_altitude(z_m, r0_m);
    std::size_t b = 0;
    while (b + 1 < kLayers.size() && h >= kLayers[b + 1].base_h_m) {
        ++b;
    }
    const Layer& l = kLayers[b];
    const double t = l.base_t_k + l.lapse_k_m * (h - l.base_h_m);
    double p = 0.0;
    if (l.lapse_k_m != 0.0) {
        p = l.base_p_pa * std::pow(l.base_t_k / t, kG0 * kMolarMass / (kGasConstant * l.lapse_k_m));
    } else {
        p = l.base_p_pa * std::exp(-kG0 * kMolarMass * (h - l.base_h_m) / (kGasConstant * l.base_t_k));
    }
    return {t, p, p * kMolarMass / (kGasConstant * t), std::sqrt(kGamma * kGasConstant * t / kMolarMass)};
}

[[nodiscard]] inline AtmosphereState atmosphere(const AtmosphereParams& p, double z_m) {
    switch (p.model) {
        case AtmosphereModel::None:
            return {};
        case AtmosphereModel::Constant:
            return p.constant;
        case AtmosphereModel::Ussa1976:
            return ussa1976_state(z_m, p.earth_radius_m);
    }
    return {};
}

}  // namespace vtvl::world
