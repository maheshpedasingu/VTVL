// elements.cpp - see elements.hpp.
#include "orbit/elements.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace vtvl::orbit {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// Angle in [0, 2 pi).
double wrap(double x) {
    double w = std::fmod(x, kTwoPi);
    return w < 0.0 ? w + kTwoPi : w;
}

// Angle between unit-free vectors a and b in [0, 2 pi), measured positive about axis k
// (the orbit normal): atan2((a x b) . k / |k|, a . b).
double angle_about(const core::Vec3& a, const core::Vec3& b, const core::Vec3& k) {
    return wrap(std::atan2(core::dot(core::cross(a, b), k) / core::norm(k), core::dot(a, b)));
}

}  // namespace

OrbitSummary state_to_elements(const core::Vec3& r, const core::Vec3& v, double mu) {
    OrbitSummary s;
    const double rn = core::norm(r);
    const double vn = core::norm(v);
    const core::Vec3 hv = core::cross(r, v);
    const double h = core::norm(hv);
    const core::Vec3 nv{-hv.y, hv.x, 0.0};  // z x h
    const double n = core::norm(nv);
    const core::Vec3 ev = ((vn * vn - mu / rn) * r - core::dot(r, v) * v) / mu;
    const double e = core::norm(ev);
    s.energy = 0.5 * vn * vn - mu / rn;
    s.h = h;
    s.p = h * h / mu;
    auto& el = s.el;
    el.e = e;
    el.a = std::abs(e - 1.0) > kSmall ? -mu / (2.0 * s.energy) : std::numeric_limits<double>::infinity();
    el.i = std::acos(std::clamp(hv.z / h, -1.0, 1.0));
    const bool circular = e < kSmall;
    const bool equatorial = n / h < kSmall;  // sin i
    const core::Vec3 x{1.0, 0.0, 0.0};
    if (!equatorial) {
        el.raan = wrap(std::atan2(nv.y, nv.x));
    }
    if (!circular && !equatorial) {
        el.argp = angle_about(nv, ev, hv);
        el.nu = angle_about(ev, r, hv);
    } else if (circular && !equatorial) {
        el.argp = 0.0;
        el.nu = angle_about(nv, r, hv);  // argument of latitude
    } else if (!circular && equatorial) {
        el.raan = 0.0;
        el.argp = angle_about(x, ev, hv);  // longitude of periapsis
        el.nu = angle_about(ev, r, hv);
    } else {
        el.raan = 0.0;
        el.argp = 0.0;
        el.nu = angle_about(x, r, hv);  // true longitude
    }
    s.periapsis_m = s.p / (1.0 + e);
    if (e < 1.0 - kSmall) {
        s.apoapsis_m = s.p / (1.0 - e);
        s.period_s = kTwoPi * std::sqrt(el.a * el.a * el.a / mu);
    } else {
        s.apoapsis_m = std::numeric_limits<double>::infinity();
        s.period_s = std::numeric_limits<double>::infinity();
    }
    return s;
}

State elements_to_state(const OrbitalElements& el, double mu) {
    if (std::abs(el.e - 1.0) <= kSmall) {
        throw std::invalid_argument("elements_to_state: parabolic orbit (e = 1) not supported");
    }
    if ((el.e < 1.0) != (el.a > 0.0)) {
        throw std::invalid_argument("elements_to_state: a > 0 needs e < 1, a < 0 needs e > 1");
    }
    const double p = el.a * (1.0 - el.e * el.e);
    const double denom = 1.0 + el.e * std::cos(el.nu);
    if (denom <= 0.0) {
        throw std::invalid_argument("elements_to_state: true anomaly beyond the hyperbola's asymptote");
    }
    // Perifocal frame (P toward periapsis, Q 90 deg ahead in the orbit plane).
    const double rr = p / denom;
    const double sq = std::sqrt(mu / p);
    const core::Vec3 r_pf{rr * std::cos(el.nu), rr * std::sin(el.nu), 0.0};
    const core::Vec3 v_pf{-sq * std::sin(el.nu), sq * (el.e + std::cos(el.nu)), 0.0};
    // Rotation R3(-RAAN) R1(-i) R3(-argp).
    const double cO = std::cos(el.raan), sO = std::sin(el.raan);
    const double ci = std::cos(el.i), si = std::sin(el.i);
    const double cw = std::cos(el.argp), sw = std::sin(el.argp);
    const core::Vec3 P{cO * cw - sO * sw * ci, sO * cw + cO * sw * ci, sw * si};
    const core::Vec3 Q{-cO * sw - sO * cw * ci, -sO * sw + cO * cw * ci, cw * si};
    return {r_pf.x * P + r_pf.y * Q, v_pf.x * P + v_pf.y * Q};
}

}  // namespace vtvl::orbit
