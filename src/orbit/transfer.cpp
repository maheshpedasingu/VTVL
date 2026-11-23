// transfer.cpp - see transfer.hpp.
#include "orbit/transfer.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "orbit/kepler.hpp"

namespace vtvl::orbit {

Hohmann hohmann(double r1, double r2, double mu) {
    if (!(r1 > 0.0) || !(r2 > 0.0)) {
        throw std::invalid_argument("hohmann: radii must be positive");
    }
    Hohmann h;
    h.a_transfer = 0.5 * (r1 + r2);
    h.dv1 = std::sqrt(mu / r1) * (std::sqrt(2.0 * r2 / (r1 + r2)) - 1.0);
    h.dv2 = std::sqrt(mu / r2) * (1.0 - std::sqrt(2.0 * r1 / (r1 + r2)));
    h.time_s = std::numbers::pi * std::sqrt(h.a_transfer * h.a_transfer * h.a_transfer / mu);
    return h;
}

LambertSolution lambert(const core::Vec3& r1v, const core::Vec3& r2v, double tof, double mu, bool prograde) {
    if (!(tof > 0.0)) {
        throw std::invalid_argument("lambert: time of flight must be positive");
    }
    const double r1 = core::norm(r1v), r2 = core::norm(r2v);
    const double cosdnu = std::clamp(core::dot(r1v, r2v) / (r1 * r2), -1.0, 1.0);
    double dnu = std::acos(cosdnu);
    const double cz = core::cross(r1v, r2v).z;
    // Short way if the motion from r1 to r2 in the chosen sense turns by less than 180 deg.
    if ((prograde && cz < 0.0) || (!prograde && cz >= 0.0)) {
        dnu = 2.0 * std::numbers::pi - dnu;
    }
    if (std::abs(std::sin(dnu)) < 1e-8 && std::cos(dnu) < 0.0) {
        throw std::invalid_argument("lambert: transfer angle of 180 deg, plane undefined");
    }
    if (std::abs(dnu) < 1e-8 || std::abs(dnu - 2.0 * std::numbers::pi) < 1e-8) {
        throw std::invalid_argument("lambert: transfer angle of 0 deg");
    }
    const double d = dnu < std::numbers::pi ? 1.0 : -1.0;
    const double A = d * std::sqrt(r1 * r2 * (1.0 + cosdnu));
    const double sm = std::sqrt(mu);

    // Time of flight as a function of psi; y < 0 (only possible for A > 0) has no solution and
    // lies on the short-time side, so it is reported as a time of 0.
    const auto time_of = [&](double psi, double& y) {
        const double c2 = stumpff_c2(psi), c3 = stumpff_c3(psi);
        y = r1 + r2 + A * (psi * c3 - 1.0) / std::sqrt(c2);
        if (y < 0.0) {
            return 0.0;
        }
        const double chi = std::sqrt(y / c2);
        return (chi * chi * chi * c3 + A * std::sqrt(y)) / sm;
    };

    // Zero-revolution branch: t(psi) increases from psi_low up to psi -> 4 pi^2 (t -> infinity).
    double lo = -4.0 * std::numbers::pi, hi = 4.0 * std::numbers::pi * std::numbers::pi;
    double y = 0.0;
    for (int k = 0; k < 60 && time_of(lo, y) > tof; ++k) {
        lo = 2.0 * lo - 1.0;  // more hyperbolic: shorter transfers
    }
    LambertSolution sol;
    double psi = 0.5 * (lo + hi);
    bool converged = false;
    for (int it = 0; it < 500; ++it) {
        psi = 0.5 * (lo + hi);
        const double t = time_of(psi, y);
        sol.iterations = it + 1;
        if (y >= 0.0 && std::abs(t - tof) <= 1e-12 * tof) {
            converged = true;
            break;
        }
        if (t < tof) {
            lo = psi;
        } else {
            hi = psi;
        }
        if (hi - lo < 1e-15 * std::max(1.0, std::abs(psi))) {
            converged = y >= 0.0 && std::abs(t - tof) <= 1e-9 * tof;
            break;
        }
    }
    if (!converged) {
        throw std::runtime_error("lambert: no zero-revolution solution found");
    }
    const double f = 1.0 - y / r1;
    const double g = A * std::sqrt(y / mu);
    const double gd = 1.0 - y / r2;
    sol.v1 = (r2v - f * r1v) / g;
    sol.v2 = (gd * r2v - r1v) / g;
    sol.psi = psi;
    return sol;
}

}  // namespace vtvl::orbit
