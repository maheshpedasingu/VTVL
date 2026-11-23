// kepler.cpp - see kepler.hpp.
#include "orbit/kepler.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vtvl::orbit {

// For |psi| < 0.1 the Taylor series (10 terms, truncation below 1e-25) is used: the closed
// forms lose digits to cancellation there (1 - cos sqrt(psi) for small psi). Beyond it c2 is
// written as 2 sin^2(s/2)/psi, which has no cancellation; c3's (s - sin s)/s^3 loses at most
// a factor 6/|psi| < 60 in relative precision at the switch point.
namespace {
constexpr double kSeriesLimit = 0.1;
}  // namespace

double stumpff_c2(double psi) {
    if (psi >= kSeriesLimit) {
        const double h = std::sin(0.5 * std::sqrt(psi));
        return 2.0 * h * h / psi;
    }
    if (psi <= -kSeriesLimit) {
        const double h = std::sinh(0.5 * std::sqrt(-psi));
        return -2.0 * h * h / psi;
    }
    // sum_k (-psi)^k / (2k + 2)!
    double term = 0.5, sum = 0.5;
    for (int k = 1; k < 10; ++k) {
        term *= -psi / ((2.0 * k + 1.0) * (2.0 * k + 2.0));
        sum += term;
    }
    return sum;
}

double stumpff_c3(double psi) {
    if (psi >= kSeriesLimit) {
        const double s = std::sqrt(psi);
        return (s - std::sin(s)) / (psi * s);
    }
    if (psi <= -kSeriesLimit) {
        const double s = std::sqrt(-psi);
        return (std::sinh(s) - s) / (-psi * s);
    }
    // sum_k (-psi)^k / (2k + 3)!
    double term = 1.0 / 6.0, sum = 1.0 / 6.0;
    for (int k = 1; k < 10; ++k) {
        term *= -psi / ((2.0 * k + 2.0) * (2.0 * k + 3.0));
        sum += term;
    }
    return sum;
}

State kepler_propagate(const State& s0, double dt, double mu) {
    const double r0 = core::norm(s0.r);
    const double v0 = core::norm(s0.v);
    const double sm = std::sqrt(mu);
    const double rv = core::dot(s0.r, s0.v);
    const double alpha = 2.0 / r0 - v0 * v0 / mu;
    if (alpha > 1e-12) {  // ellipse: whole periods change nothing
        const double period = 2.0 * std::numbers::pi / (sm * std::pow(alpha, 1.5));
        dt = std::fmod(dt, period);
    }
    if (dt == 0.0) {
        return s0;
    }
    double chi;
    if (alpha > 1e-12) {
        chi = sm * dt * alpha;
    } else if (alpha < -1e-12) {
        const double a = 1.0 / alpha;
        const double sg = dt > 0.0 ? 1.0 : -1.0;
        chi = sg * std::sqrt(-a) *
              std::log((-2.0 * mu * alpha * dt) / (rv + sg * std::sqrt(-mu * a) * (1.0 - r0 * alpha)));
    } else {
        chi = sm * dt / r0;
    }
    double c2 = 0.0, c3 = 0.0, psi = 0.0, r = r0;
    bool converged = false;
    for (int it = 0; it < 200; ++it) {
        psi = chi * chi * alpha;
        c2 = stumpff_c2(psi);
        c3 = stumpff_c3(psi);
        r = chi * chi * c2 + rv / sm * chi * (1.0 - psi * c3) + r0 * (1.0 - psi * c2);
        const double delta = (sm * dt - chi * chi * chi * c3 - rv / sm * chi * chi * c2 - r0 * chi * (1.0 - psi * c3)) / r;
        chi += delta;
        if (std::abs(delta) < 1e-12 * std::max(1.0, std::abs(chi))) {
            converged = true;
            break;
        }
    }
    if (!converged) {
        throw std::runtime_error("kepler_propagate: universal-variable iteration did not converge");
    }
    psi = chi * chi * alpha;
    c2 = stumpff_c2(psi);
    c3 = stumpff_c3(psi);
    r = chi * chi * c2 + rv / sm * chi * (1.0 - psi * c3) + r0 * (1.0 - psi * c2);
    const double f = 1.0 - chi * chi / r0 * c2;
    const double g = dt - chi * chi * chi / sm * c3;
    const double gd = 1.0 - chi * chi / r * c2;
    const double fd = sm / (r * r0) * chi * (psi * c3 - 1.0);
    return {f * s0.r + g * s0.v, fd * s0.r + gd * s0.v};
}

}  // namespace vtvl::orbit
