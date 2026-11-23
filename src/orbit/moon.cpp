// moon.cpp - see moon.hpp.
#include "orbit/moon.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vtvl::orbit::moon {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kDay = 86400.0;
constexpr double kYear = 365.25 * kDay;

double rate(double period_s) { return period_s == 0.0 ? 0.0 : 2.0 * std::numbers::pi / period_s; }

}  // namespace

State state(double tdb_s, const MeanOrbit& o) {
    if (!(o.e >= 0.0 && o.e < 1.0) || !(o.period_days > 0.0)) {
        throw std::invalid_argument("moon: invalid mean orbit");
    }
    const double node_rate = -rate(o.node_period_years * kYear);
    const double argp_rate = rate(o.apsis_period_years * kYear);
    const double m_rate = rate(o.period_days * kDay) - node_rate - argp_rate;
    const double raan = o.raan0_deg * kDeg + node_rate * tdb_s;
    const double argp = o.argp0_deg * kDeg + argp_rate * tdb_s;
    const double m = std::remainder(o.m0_deg * kDeg + m_rate * tdb_s, 2.0 * std::numbers::pi);
    // Kepler's equation by Newton from E = M + e sin M (e = 0.0554 converges in a few steps).
    double ea = m + o.e * std::sin(m);
    for (int it = 0; it < 20; ++it) {
        const double d = (ea - o.e * std::sin(ea) - m) / (1.0 - o.e * std::cos(ea));
        ea -= d;
        if (std::abs(d) < 1e-15) {
            break;
        }
    }
    const double one_m_ecos = 1.0 - o.e * std::cos(ea);
    const double nu =
        2.0 * std::atan2(std::sqrt(1.0 + o.e) * std::sin(ea / 2.0), std::sqrt(1.0 - o.e) * std::cos(ea / 2.0));
    const double r = o.a * one_m_ecos;
    // Rates: dE/dt = dM/dt / (1 - e cos E), dr/dt = a e sin E dE/dt, dnu/dt = sqrt(1 - e^2) dE/dt / (1 - e cos E).
    const double ea_dot = m_rate / one_m_ecos;
    const double r_dot = o.a * o.e * std::sin(ea) * ea_dot;
    const double u_dot = argp_rate + std::sqrt(1.0 - o.e * o.e) * ea_dot / one_m_ecos;
    // Ecliptic coordinates: R3(-raan) R1(-i) R3(-argp) applied to (r cos nu, r sin nu, 0).
    const double u = argp + nu;
    const double ci = std::cos(o.i_deg * kDeg), si = std::sin(o.i_deg * kDeg);
    const double cO = std::cos(raan), sO = std::sin(raan), cu = std::cos(u), su = std::sin(u);
    const core::Vec3 p{r * (cO * cu - sO * su * ci), r * (sO * cu + cO * su * ci), r * su * si};
    const core::Vec3 p_u{r * (-cO * su - sO * cu * ci), r * (-sO * su + cO * cu * ci), r * cu * si};
    const core::Vec3 p_raan{-p.y, p.x, 0.0};
    const core::Vec3 v = (r_dot / r) * p + u_dot * p_u + node_rate * p_raan;
    const double ce = std::cos(kObliquityJ2000), se = std::sin(kObliquityJ2000);
    const auto to_eq = [ce, se](const core::Vec3& w) { return core::Vec3{w.x, ce * w.y - se * w.z, se * w.y + ce * w.z}; };
    return {to_eq(p), to_eq(v)};
}

core::Vec3 position(double tdb_s, const MeanOrbit& o) { return state(tdb_s, o).r; }

}  // namespace vtvl::orbit::moon
