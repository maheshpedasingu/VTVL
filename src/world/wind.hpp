// wind.hpp - wind, turbulence and a discrete gust (Phase 8a, model M-17).
//
// The wind is the velocity of the air in the local frame, w_L(z, t):
//
//   mean (steady, sheared):  W(z) = W_ref (max(z, z_min) / z_ref)^alpha,
//                            horizontal, blowing TOWARD azimuth psi (from local x
//                            toward local y): w_mean = W(z) (cos psi, sin psi, 0).
//                            alpha = 1/7 is the usual exponent for open, neutral
//                            conditions; it is a scenario value.
//   turbulence:              three independent first-order Gauss-Markov processes
//                            (two horizontal, sigma_h; vertical, sigma_v), each
//                            x_{k+1} = phi x_k + sigma sqrt(1 - phi^2) n_k,
//                            phi = exp(-h / tau), started from its stationary
//                            distribution. A TEMPORAL model: the classical spatial
//                            turbulence spectra (Dryden, von Karman) assume the
//                            vehicle flies through frozen turbulence at a speed well
//                            above the gust speeds, which a hovering lander does not.
//   discrete gust:           the "1 - cosine" shape, w_g = A/2 (1 - cos(2 pi (t - t0)/T))
//                            for t0 <= t <= t0 + T, along azimuth psi_g.
//
// The turbulence is updated once per tick from its own random stream (id 100,
// separate from the sensors'), so a seed reproduces it exactly. During a tick the
// turbulence and gust are held; the mean profile is evaluated at each RK4 stage.
// Aerodynamic forces use the air-relative velocity v - w (M-6).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "core/random.hpp"
#include "core/vec3.hpp"

namespace vtvl::world {

inline constexpr std::uint64_t kStreamWind = 100;

struct WindParams {
    bool enabled{false};
    double reference_speed_m_s{0.0};
    double reference_height_m{10.0};
    double shear_exponent{1.0 / 7.0};
    double min_height_m{1.0};
    double direction_rad{0.0};  // the wind blows toward this azimuth
    double turbulence_sigma_horizontal_m_s{0.0};
    double turbulence_sigma_vertical_m_s{0.0};
    double turbulence_time_s{1.0};
    double gust_amplitude_m_s{0.0};
    double gust_start_s{0.0};
    double gust_duration_s{0.0};
    double gust_direction_rad{0.0};
};

[[nodiscard]] inline core::Vec3 mean_wind_L(const WindParams& p, double z) {
    if (!p.enabled || p.reference_speed_m_s == 0.0) {
        return {};
    }
    const double s = p.reference_speed_m_s *
                     std::pow(std::max(z, p.min_height_m) / p.reference_height_m, p.shear_exponent);
    return {s * std::cos(p.direction_rad), s * std::sin(p.direction_rad), 0.0};
}

[[nodiscard]] inline core::Vec3 gust_L(const WindParams& p, double t) {
    if (!p.enabled || p.gust_amplitude_m_s == 0.0 || t < p.gust_start_s || t > p.gust_start_s + p.gust_duration_s) {
        return {};
    }
    const double a =
        0.5 * p.gust_amplitude_m_s * (1.0 - std::cos(2.0 * std::numbers::pi * (t - p.gust_start_s) / p.gust_duration_s));
    return {a * std::cos(p.gust_direction_rad), a * std::sin(p.gust_direction_rad), 0.0};
}

class Turbulence {
public:
    Turbulence(const WindParams& p, std::uint64_t seed) : p_(p), rng_(seed, kStreamWind) {
        if (active()) {
            x_ = {p_.turbulence_sigma_horizontal_m_s * rng_.normal(), p_.turbulence_sigma_horizontal_m_s * rng_.normal(),
                  p_.turbulence_sigma_vertical_m_s * rng_.normal()};
        }
    }

    [[nodiscard]] bool active() const {
        return p_.enabled && (p_.turbulence_sigma_horizontal_m_s > 0.0 || p_.turbulence_sigma_vertical_m_s > 0.0);
    }

    // Advance by h seconds (exact discretisation of the Gauss-Markov process).
    void step(double h) {
        if (!active()) {
            return;
        }
        const double phi = std::exp(-h / p_.turbulence_time_s);
        const double q = std::sqrt(std::max(0.0, 1.0 - phi * phi));
        x_.x = phi * x_.x + p_.turbulence_sigma_horizontal_m_s * q * rng_.normal();
        x_.y = phi * x_.y + p_.turbulence_sigma_horizontal_m_s * q * rng_.normal();
        x_.z = phi * x_.z + p_.turbulence_sigma_vertical_m_s * q * rng_.normal();
    }

    [[nodiscard]] const core::Vec3& value() const { return x_; }

private:
    WindParams p_;
    core::Rng rng_;
    core::Vec3 x_{};
};

}  // namespace vtvl::world
