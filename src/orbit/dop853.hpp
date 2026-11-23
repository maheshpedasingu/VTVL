// dop853.hpp - adaptive Dormand-Prince 8(5,3) integration (Phase 12; decision F1, E4).
//
// One embedded explicit Runge-Kutta method of order 8 with a combined 5th/3rd-order error
// estimate (Hairer, Norsett, Wanner, Solving ODEs I, Sec. II.10, code DOP853). The step
// control follows SciPy's solve_ivp implementation of the same method, so the Python
// reference (python/vtvl/orbit.py) and this code take essentially the same steps:
//   scale_i = atol + max(|y_i|, |y_new,i|) rtol
//   err = |h| |E5 K / scale|^2 / sqrt((|E5 K / scale|^2 + 0.01 |E3 K / scale|^2) n)
//   accepted if err < 1; new h = h * clamp(0.9 err^(-1/8), 0.2, 10) (no growth after a rejection)
// The first step is chosen as in Hairer's book (SciPy's select_initial_step). The last
// step is shortened to land exactly on t1. No dense output yet.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>

#include "orbit/dop853_coefficients.hpp"

namespace vtvl::orbit {

struct IntegrationOptions {
    double rtol{1e-12};
    double atol{1e-9};
    double max_step{std::numeric_limits<double>::infinity()};
    long max_steps{20'000'000};
};

template <std::size_t N>
struct IntegrationResult {
    std::array<double, N> y{};
    double t{0.0};
    long steps{0};        // accepted
    long rejected{0};
    long evaluations{0};  // right-hand-side calls
    bool ok{false};
    std::string error;
};

namespace detail {

template <std::size_t N>
double rms(const std::array<double, N>& x, const std::array<double, N>& scale) {
    double s = 0.0;
    for (std::size_t i = 0; i < N; ++i) {
        const double v = x[i] / scale[i];
        s += v * v;
    }
    return std::sqrt(s / static_cast<double>(N));
}

}  // namespace detail

// Integrates dy/dt = f(t, y) from (t0, y0) to t1 (t1 may be below t0).
template <std::size_t N, class F>
IntegrationResult<N> integrate_dop853(F&& f, double t0, const std::array<double, N>& y0, double t1,
                                      const IntegrationOptions& opt = {}) {
    using Vec = std::array<double, N>;
    namespace c = dop853;
    constexpr int S = c::kStages;
    constexpr double kSafety = 0.9, kMinFactor = 0.2, kMaxFactor = 10.0, kExponent = -1.0 / 8.0;
    IntegrationResult<N> res;
    res.t = t0;
    res.y = y0;
    if (t1 == t0) {
        res.ok = true;
        return res;
    }
    const double dir = t1 > t0 ? 1.0 : -1.0;
    Vec f0 = f(t0, y0);
    ++res.evaluations;

    // Initial step (Hairer; SciPy select_initial_step with error-estimator order 7).
    const double interval = std::abs(t1 - t0);
    double h_abs;
    {
        Vec scale{};
        for (std::size_t i = 0; i < N; ++i) {
            scale[i] = opt.atol + std::abs(y0[i]) * opt.rtol;
        }
        const double d0 = detail::rms(y0, scale);
        const double d1 = detail::rms(f0, scale);
        double h0 = (d0 < 1e-5 || d1 < 1e-5) ? 1e-6 : 0.01 * d0 / d1;
        h0 = std::min(h0, interval);
        Vec y1{};
        for (std::size_t i = 0; i < N; ++i) {
            y1[i] = y0[i] + h0 * dir * f0[i];
        }
        const Vec f1 = f(t0 + h0 * dir, y1);
        ++res.evaluations;
        Vec df{};
        for (std::size_t i = 0; i < N; ++i) {
            df[i] = f1[i] - f0[i];
        }
        const double d2 = detail::rms(df, scale) / h0;
        const double h1 = (d1 <= 1e-15 && d2 <= 1e-15) ? std::max(1e-6, h0 * 1e-3)
                                                        : std::pow(0.01 / std::max(d1, d2), 1.0 / 8.0);
        h_abs = std::min({100.0 * h0, h1, interval});
    }

    std::array<Vec, S + 1> K{};
    double t = t0;
    Vec y = y0;
    Vec fy = f0;
    while (dir * (t1 - t) > 0.0) {
        if (res.steps + res.rejected >= opt.max_steps) {
            res.error = "too many steps";
            res.t = t;
            res.y = y;
            return res;
        }
        const double min_step = 10.0 * std::abs(std::nextafter(t, dir * std::numeric_limits<double>::infinity()) - t);
        h_abs = std::clamp(h_abs, min_step, opt.max_step);
        bool accepted = false;
        bool rejected_once = false;
        while (!accepted) {
            if (h_abs < min_step) {
                res.error = "step size too small";
                res.t = t;
                res.y = y;
                return res;
            }
            double t_new = t + dir * h_abs;
            if (dir * (t_new - t1) > 0.0) {
                t_new = t1;
            }
            const double h = t_new - t;
            const double ha = std::abs(h);
            // Stages.
            K[0] = fy;
            for (int s = 1; s < S; ++s) {
                Vec ys = y;
                for (int k = 0; k < s; ++k) {
                    const double a = c::A[static_cast<std::size_t>(s)][static_cast<std::size_t>(k)];
                    if (a != 0.0) {
                        for (std::size_t i = 0; i < N; ++i) {
                            ys[i] += h * a * K[static_cast<std::size_t>(k)][i];
                        }
                    }
                }
                K[static_cast<std::size_t>(s)] = f(t + c::C[static_cast<std::size_t>(s)] * h, ys);
            }
            Vec y_new = y;
            for (int k = 0; k < S; ++k) {
                const double b = c::B[static_cast<std::size_t>(k)];
                for (std::size_t i = 0; i < N; ++i) {
                    y_new[i] += h * b * K[static_cast<std::size_t>(k)][i];
                }
            }
            const Vec f_new = f(t_new, y_new);
            K[S] = f_new;
            res.evaluations += S;  // 11 new stages + f_new
            // Error estimate.
            double e5 = 0.0, e3 = 0.0;
            for (std::size_t i = 0; i < N; ++i) {
                const double sc = opt.atol + std::max(std::abs(y[i]), std::abs(y_new[i])) * opt.rtol;
                double s5 = 0.0, s3 = 0.0;
                for (int k = 0; k <= S; ++k) {
                    s5 += c::E5[static_cast<std::size_t>(k)] * K[static_cast<std::size_t>(k)][i];
                    s3 += c::E3[static_cast<std::size_t>(k)] * K[static_cast<std::size_t>(k)][i];
                }
                e5 += (s5 / sc) * (s5 / sc);
                e3 += (s3 / sc) * (s3 / sc);
            }
            double err = 0.0;
            if (e5 != 0.0 || e3 != 0.0) {
                err = ha * e5 / std::sqrt((e5 + 0.01 * e3) * static_cast<double>(N));
            }
            if (err < 1.0) {
                double factor = err == 0.0 ? kMaxFactor : std::min(kMaxFactor, kSafety * std::pow(err, kExponent));
                if (rejected_once) {
                    factor = std::min(1.0, factor);
                }
                h_abs = ha * factor;
                accepted = true;
                t = t_new;
                y = y_new;
                fy = f_new;
                ++res.steps;
            } else {
                h_abs = ha * std::max(kMinFactor, kSafety * std::pow(err, kExponent));
                rejected_once = true;
                ++res.rejected;
            }
        }
    }
    res.t = t;
    res.y = y;
    res.ok = true;
    return res;
}

}  // namespace vtvl::orbit
