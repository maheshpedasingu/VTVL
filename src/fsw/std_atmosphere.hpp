// std_atmosphere.hpp - the flight software's own U.S. Standard Atmosphere 1976
// (0 to 86 km), used to predict barometer readings from estimated altitude.
//
// Deliberately a separate implementation from src/world/atmosphere.hpp: the
// flight computer carries its own copy of the standard (it must not include
// world code, test V-14). Layer base pressures are chained from 101 325 Pa with
// the layer equations, as in the Python reference; a unit test compares it with
// the world model.
//
//   H = r0 z / (r0 + z),  T = T_b + L_b (H - H_b)
//   p = p_b (T_b / T)^(g0 M0 / (R* L_b))   or   p_b exp(-g0 M0 (H - H_b) / (R* T_b))
//   dp/dz = -rho g0 (r0 / (r0 + z))^2,  rho = p M0 / (R* T),  a = sqrt(1.4 R* T / M0)
//
// Below sea level the troposphere equations are used as they stand (a biased
// barometer can read slightly above 101 325 Pa). Above 86 km: p = 0, dp/dz = 0.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace vtvl::fsw {

struct StdAtmospherePoint {
    double pressure_pa{0.0};
    double dp_dz_pa_m{0.0};
    double density_kg_m3{0.0};
    double speed_of_sound_m_s{0.0};
};

class StdAtmosphere {
public:
    explicit StdAtmosphere(double r0_m) : r0_(r0_m) {
        double t_b = 288.15;
        double p_b = 101325.0;
        for (std::size_t i = 0; i < kN; ++i) {
            t_base_[i] = t_b;
            p_base_[i] = p_b;
            if (i + 1 < kN) {
                const double dh = kHb[i + 1] - kHb[i];
                const double t_next = t_b + kLapse[i] * dh;
                p_b = (kLapse[i] == 0.0) ? p_b * std::exp(-kG0 * kM0 * dh / (kRStar * t_b))
                                         : p_b * std::pow(t_b / t_next, kG0 * kM0 / (kRStar * kLapse[i]));
                t_b = t_next;
            }
        }
    }

    [[nodiscard]] StdAtmospherePoint at(double z_m) const {
        const double h = r0_ * z_m / (r0_ + z_m);
        if (h > kHTop) {
            return {};
        }
        std::size_t i = kN - 1;
        while (i > 0 && h < kHb[i]) {
            --i;
        }
        const double t = t_base_[i] + kLapse[i] * (h - kHb[i]);
        const double p = (kLapse[i] == 0.0)
                             ? p_base_[i] * std::exp(-kG0 * kM0 * (h - kHb[i]) / (kRStar * t_base_[i]))
                             : p_base_[i] * std::pow(t_base_[i] / t, kG0 * kM0 / (kRStar * kLapse[i]));
        const double rho = p * kM0 / (kRStar * t);
        const double dh_dz = (r0_ / (r0_ + z_m)) * (r0_ / (r0_ + z_m));
        return {p, -rho * kG0 * dh_dz, rho, std::sqrt(1.4 * kRStar * t / kM0)};
    }

private:
    static constexpr std::size_t kN = 7;
    static constexpr double kG0 = 9.80665;     // m/s^2, standard gravity (defined)
    static constexpr double kM0 = 0.0289644;   // kg/mol, USSA-1976 mean molar mass
    static constexpr double kRStar = 8.31432;  // J/(mol K), USSA-1976 gas constant
    static constexpr double kHTop = 84852.0;   // m, geopotential altitude of 86 km
    static constexpr std::array<double, kN> kHb{0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0};
    static constexpr std::array<double, kN> kLapse{-0.0065, 0.0, 0.0010, 0.0028, 0.0, -0.0028, -0.0020};
    double r0_;
    std::array<double, kN> t_base_{};
    std::array<double, kN> p_base_{};
};

}  // namespace vtvl::fsw
