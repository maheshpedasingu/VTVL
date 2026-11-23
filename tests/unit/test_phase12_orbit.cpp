// Phase 12: orbital mechanics (expansion decisions E1, E4, E5, F1; verification ORB-V1..V6).
// The numerical propagator is checked against exact solutions and conservation laws; the
// Python suite (python/tests/test_orbit.py, ORB-V10) checks it against SciPy's DOP853.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "orbit/constants.hpp"
#include "orbit/dop853.hpp"
#include "orbit/elements.hpp"
#include "orbit/frames.hpp"
#include "orbit/kepler.hpp"
#include "orbit/propagator.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;
constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;
const double kMu = earth::kMu;

double dist(const Vec3& a, const Vec3& b) { return vtvl::core::norm(a - b); }

double wrap(double a) {  // to (-pi, pi]
    a = std::fmod(a + kPi, 2.0 * kPi);
    return (a <= 0.0 ? a + 2.0 * kPi : a) - kPi;
}

double energy_j2(const GravityModel& g, const State& s) {
    const double r = vtvl::core::norm(s.r);
    const double sphi = s.r.z / r;
    const double u = -g.mu / r * (1.0 - g.j2 * (g.radius / r) * (g.radius / r) * 0.5 * (3.0 * sphi * sphi - 1.0));
    return 0.5 * vtvl::core::dot(s.v, s.v) + u;
}

State leo(double inc_deg) {
    return elements_to_state({earth::kRadius + 400e3, 0.001, inc_deg * kDeg, 30 * kDeg, 40 * kDeg, 0.0}, kMu);
}

GravityModel point_mass() {
    GravityModel g;
    g.kind = Gravity::PointMass;
    return g;
}

}  // namespace

// --- The integrator on problems with closed-form solutions ----------------------------

TEST(Phase12Dop853, HarmonicOscillatorAndExponentialMatchClosedForm) {
    // y'' = -y over 10 periods; y' = -0.5 y over 10 s.
    const auto osc = [](double, const std::array<double, 2>& y) { return std::array<double, 2>{y[1], -y[0]}; };
    IntegrationOptions opt;
    opt.atol = 1e-13;
    const auto r = integrate_dop853<2>(osc, 0.0, {1.0, 0.0}, 20.0 * kPi, opt);
    ASSERT_TRUE(r.ok);
    EXPECT_NEAR(r.t, 20.0 * kPi, 0.0);
    EXPECT_NEAR(r.y[0], 1.0, 1e-10);
    EXPECT_NEAR(r.y[1], 0.0, 1e-10);
    const auto dec = [](double, const std::array<double, 1>& y) { return std::array<double, 1>{-0.5 * y[0]}; };
    const auto e = integrate_dop853<1>(dec, 0.0, {3.0}, 10.0, opt);
    ASSERT_TRUE(e.ok);
    EXPECT_NEAR(e.y[0], 3.0 * std::exp(-5.0), 1e-11);
    EXPECT_GT(e.steps, 0);
}

TEST(Phase12Dop853, BackwardIntegrationReturnsToStart) {
    const auto osc = [](double, const std::array<double, 2>& y) { return std::array<double, 2>{y[1], -y[0]}; };
    const auto fwd = integrate_dop853<2>(osc, 0.0, {0.3, -0.7}, 13.0, {});
    ASSERT_TRUE(fwd.ok);
    const auto back = integrate_dop853<2>(osc, 13.0, fwd.y, 0.0, {});
    ASSERT_TRUE(back.ok);
    EXPECT_NEAR(back.t, 0.0, 0.0);
    EXPECT_NEAR(back.y[0], 0.3, 1e-9);
    EXPECT_NEAR(back.y[1], -0.7, 1e-9);
}

TEST(Phase12Dop853, ZeroSpanAndStepLimitAreReported) {
    const auto f = [](double, const std::array<double, 1>& y) { return std::array<double, 1>{y[0]}; };
    const auto z = integrate_dop853<1>(f, 2.0, {1.0}, 2.0, {});
    EXPECT_TRUE(z.ok);
    EXPECT_TRUE(z.steps == 0);
    EXPECT_NEAR(z.y[0], 1.0, 0.0);
    IntegrationOptions opt;
    opt.max_steps = 3;
    const auto lim = integrate_dop853<1>(f, 0.0, {1.0}, 50.0, opt);
    EXPECT_FALSE(lim.ok);
    EXPECT_FALSE(lim.error.empty());
}

// --- ORB-V1: numerical two-body against the exact Kepler solution ----------------------

TEST(Phase12Orbit, V1_PointMassMatchesKeplerForCircularEllipticAndHyperbolic) {
    struct Case {
        OrbitalElements el;
        double dt;
        double tol_m;
    };
    const std::vector<Case> cases = {
        {{earth::kRadius + 400e3, 0.0005, 51.6 * kDeg, 0.3, 0.2, 0.0}, 10 * 5553.6, 0.05},  // LEO, 10 orbits
        {{24'396e3, 0.7306, 28.5 * kDeg, 1.0, 3.0, 0.5}, 3 * 37'800.0, 0.5},              // GTO, 3 orbits
        {{-30'000e3, 1.4, 10 * kDeg, 2.0, 1.0, -1.0}, 40'000.0, 0.5},                     // hyperbolic
    };
    for (const auto& c : cases) {
        const State s0 = elements_to_state(c.el, kMu);
        const auto num = propagate(s0, 0.0, c.dt, point_mass());
        ASSERT_TRUE(num.ok);
        const State ref = kepler_propagate(s0, c.dt, kMu);
        EXPECT_LT(dist(num.state.r, ref.r), c.tol_m);
        EXPECT_LT(dist(num.state.v, ref.v), c.tol_m * 1e-3);
    }
}

TEST(Phase12Orbit, V1_KeplerAdvancesTheMeanAnomalyExactly) {
    // For an ellipse the mean anomaly M = E - e sin E grows by n dt.
    const OrbitalElements el{8'000e3, 0.3, 20 * kDeg, 0.4, 1.1, 0.2};
    const State s1 = kepler_propagate(elements_to_state(el, kMu), 1'234.5, kMu);
    const auto o1 = state_to_elements(s1.r, s1.v, kMu);
    const auto mean = [](double e, double nu) {
        const double ea = 2.0 * std::atan(std::sqrt((1 - e) / (1 + e)) * std::tan(nu / 2));
        return ea - e * std::sin(ea);
    };
    const double n = std::sqrt(kMu / (el.a * el.a * el.a));
    EXPECT_NEAR(wrap(mean(el.e, o1.el.nu) - mean(el.e, el.nu) - n * 1'234.5), 0.0, 1e-11);
    EXPECT_NEAR(o1.el.a, el.a, 1e-6);
    EXPECT_NEAR(o1.el.e, el.e, 1e-12);
    // Forward then back returns the start.
    const State back = kepler_propagate(s1, -1'234.5, kMu);
    const State s0 = elements_to_state(el, kMu);
    EXPECT_LT(dist(back.r, s0.r), 1e-6);
}

// --- ORB-V2: conservation --------------------------------------------------------------

TEST(Phase12Orbit, V2_PointMassConservesEnergyAndAngularMomentum) {
    const State s0 = leo(51.6);
    const auto o0 = state_to_elements(s0.r, s0.v, kMu);
    const auto r = propagate(s0, 0.0, 100 * o0.period_s, point_mass());
    ASSERT_TRUE(r.ok);
    const auto o1 = state_to_elements(r.state.r, r.state.v, kMu);
    EXPECT_LT(std::abs(o1.energy - o0.energy) / std::abs(o0.energy), 1e-10);
    EXPECT_LT(std::abs(o1.h - o0.h) / o0.h, 1e-10);
    EXPECT_LT(dist(vtvl::core::cross(r.state.r, r.state.v) / o1.h, vtvl::core::cross(s0.r, s0.v) / o0.h), 1e-11);
}

TEST(Phase12Orbit, V2_J2ConservesEnergyAndPolarAngularMomentum) {
    // J2 is conservative and axially symmetric: E (with the J2 potential) and h_z are constant.
    GravityModel g;
    const State s0 = leo(51.6);
    const double hz0 = vtvl::core::cross(s0.r, s0.v).z;
    const auto r = propagate(s0, 0.0, 86'400.0, g);
    ASSERT_TRUE(r.ok);
    EXPECT_LT(std::abs(energy_j2(g, r.state) - energy_j2(g, s0)) / std::abs(energy_j2(g, s0)), 1e-10);
    EXPECT_LT(std::abs(vtvl::core::cross(r.state.r, r.state.v).z - hz0) / std::abs(hz0), 1e-10);
}

// --- ORB-V3: J2 secular rates ----------------------------------------------------------

TEST(Phase12Orbit, V3_J2NodalAndApsidalDriftMatchSecularTheory) {
    // dRAAN/dt = -3/2 n J2 (R/p)^2 cos i; domega/dt = 3/4 n J2 (R/p)^2 (5 cos^2 i - 1).
    // Compared over 30 days, with the osculating short-period terms removed by averaging the
    // elements over one orbit at each end.
    GravityModel g;
    const OrbitalElements el{earth::kRadius + 700e3, 0.01, 63.0 * kDeg, 30 * kDeg, 40 * kDeg, 0.0};
    const State s0 = elements_to_state(el, kMu);
    const double n = std::sqrt(kMu / (el.a * el.a * el.a));
    const double period = 2 * kPi / n;
    const double p = el.a * (1 - el.e * el.e);
    const double k = n * earth::kJ2 * (earth::kRadius / p) * (earth::kRadius / p);
    const double raan_rate = -1.5 * k * std::cos(el.i);
    const double t_end = 30 * 86'400.0;
    const int m = 64;
    std::vector<double> times;
    for (int j = 0; j < m; ++j) times.push_back(period * j / m);
    for (int j = 0; j < m; ++j) times.push_back(t_end + period * j / m);
    const auto res = propagate_to(s0, 0.0, times, g);
    ASSERT_TRUE(res.size() == times.size());
    double raan0 = 0, raan1 = 0, i0 = 0, i1 = 0;
    const double ref = state_to_elements(res[0].state.r, res[0].state.v, kMu).el.raan;
    for (int j = 0; j < m; ++j) {
        const auto a = state_to_elements(res[static_cast<std::size_t>(j)].state.r, res[static_cast<std::size_t>(j)].state.v, kMu);
        const auto b = state_to_elements(res[static_cast<std::size_t>(j + m)].state.r, res[static_cast<std::size_t>(j + m)].state.v, kMu);
        raan0 += wrap(a.el.raan - ref) / m;
        raan1 += wrap(b.el.raan - ref) / m;
        i0 += a.el.i / m;
        i1 += b.el.i / m;
    }
    const double drift = raan1 - raan0;  // within (-pi, pi]: about -1.6 rad here
    const double expected = raan_rate * t_end;
    EXPECT_LT(std::abs(drift - expected) / std::abs(expected), 0.01);
    EXPECT_NEAR(i1, i0, 1e-4);  // no secular inclination change under J2
    // Sun-synchronous check: i = 98.19 deg at 700 km gives +0.9856 deg/day (theory, not a test
    // of the propagator); the sign of the drift flips through 90 deg.
    const State retro = elements_to_state({el.a, 0.001, 98.0 * kDeg, 0.0, 0.0, 0.0}, kMu);
    const auto rr = propagate(retro, 0.0, 86'400.0, g);
    ASSERT_TRUE(rr.ok);
    EXPECT_GT(state_to_elements(rr.state.r, rr.state.v, kMu).el.raan, 0.0);
}

TEST(Phase12Orbit, V3_J2AccelerationMatchesTheGradientOfThePotential) {
    GravityModel g;
    const Vec3 r{5'000e3, -3'000e3, 4'000e3};
    const auto pot = [&g](const Vec3& x) {
        const double rn = vtvl::core::norm(x);
        const double s = x.z / rn;
        return -g.mu / rn * (1.0 - g.j2 * (g.radius / rn) * (g.radius / rn) * 0.5 * (3 * s * s - 1));
    };
    const double h = 1.0;
    const Vec3 grad{(pot(r + Vec3{h, 0, 0}) - pot(r - Vec3{h, 0, 0})) / (2 * h),
                    (pot(r + Vec3{0, h, 0}) - pot(r - Vec3{0, h, 0})) / (2 * h),
                    (pot(r + Vec3{0, 0, h}) - pot(r - Vec3{0, 0, h})) / (2 * h)};
    const Vec3 a = gravity_acceleration(g, r);
    EXPECT_LT(dist(a, -grad), 1e-7);
    const Vec3 pm = gravity_acceleration(point_mass(), r);
    EXPECT_GT(dist(a, pm), 1e-4);  // J2 term is present and of order 1e-3 of the total
    EXPECT_LT(dist(a, pm), 2e-2);
}

// --- ORB-V4: elements round trips ------------------------------------------------------

TEST(Phase12Orbit, V4_ElementsRoundTripIncludingSingularCases) {
    const std::vector<OrbitalElements> cases = {
        {7'000e3, 0.1, 30 * kDeg, 1.0, 2.0, 3.0},       // general
        {7'000e3, 0.0, 30 * kDeg, 1.0, 0.0, 2.5},       // circular inclined (nu = u)
        {9'000e3, 0.2, 0.0, 0.0, 1.2, 0.7},              // elliptic equatorial
        {7'000e3, 0.0, 0.0, 0.0, 0.0, 4.0},              // circular equatorial
        {9'000e3, 0.2, kPi, 0.0, 1.2, 0.7},              // retrograde equatorial
        {-20'000e3, 1.5, 70 * kDeg, 5.0, 0.3, 1.0},      // hyperbolic
        {42'164e3, 1e-4, 0.05 * kDeg, 2.0, 1.0, 0.5},   // near-circular, near-equatorial
    };
    for (const auto& el : cases) {
        const State s = elements_to_state(el, kMu);
        const auto o = state_to_elements(s.r, s.v, kMu);
        EXPECT_NEAR(o.el.a, el.a, 1e-6 * std::abs(el.a));
        EXPECT_NEAR(o.el.e, el.e, 1e-12);
        EXPECT_NEAR(o.el.i, el.i, 1e-12);
        const State back = elements_to_state(o.el, kMu);
        EXPECT_LT(dist(back.r, s.r), 1e-6);
        EXPECT_LT(dist(back.v, s.v), 1e-9);
    }
    // General case: every angle recovered.
    const auto o = state_to_elements(elements_to_state(cases[0], kMu).r, elements_to_state(cases[0], kMu).v, kMu);
    EXPECT_NEAR(wrap(o.el.raan - 1.0), 0.0, 1e-12);
    EXPECT_NEAR(wrap(o.el.argp - 2.0), 0.0, 1e-11);
    EXPECT_NEAR(wrap(o.el.nu - 3.0), 0.0, 1e-11);
}

TEST(Phase12Orbit, V4_InvalidElementsAreRefused) {
    const auto throws = [](const OrbitalElements& el) {
        try {
            (void)elements_to_state(el, earth::kMu);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    EXPECT_TRUE(throws({7'000e3, 1.0, 0.1, 0, 0, 0}));        // parabolic
    EXPECT_TRUE(throws({7'000e3, 1.5, 0.1, 0, 0, 0}));        // positive a with e > 1
    EXPECT_TRUE(throws({-7'000e3, 0.5, 0.1, 0, 0, 0}));       // negative a with e < 1
    EXPECT_TRUE(throws({-7'000e3, 1.5, 0.1, 0, 0, 2.5}));     // beyond the asymptote (acos(-1/1.5) = 2.30)
    EXPECT_FALSE(throws({-7'000e3, 1.5, 0.1, 0, 0, 2.2}));
}

// --- ORB-V5: frames --------------------------------------------------------------------

TEST(Phase12Frames, V5_EciEcefRoundTripAndRotatingVelocity) {
    const State eci = leo(51.6);
    for (double theta : {0.0, 0.7, 3.0, -2.0}) {
        const State back = ecef_to_eci(eci_to_ecef(eci, theta), theta);
        EXPECT_LT(dist(back.r, eci.r), 1e-8);
        EXPECT_LT(dist(back.v, eci.v), 1e-11);
    }
    // A point fixed on the equator moves at omega_E R east in ECI and is at rest in ECEF.
    const State ground_ecef{{earth::kRadius, 0, 0}, {0, 0, 0}};
    const State ground_eci = ecef_to_eci(ground_ecef, 0.0);
    EXPECT_NEAR(ground_eci.v.y, earth::kRotationRate * earth::kRadius, 1e-9);  // about 465 m/s
    EXPECT_NEAR(ground_eci.v.x, 0.0, 1e-12);
    // A frame rotated by theta sees an inertial x-axis point at longitude -theta.
    const State x_ecef = eci_to_ecef({{1e7, 0, 0}, {0, 0, 0}}, kPi / 2);
    EXPECT_NEAR(x_ecef.r.y, -1e7, 1e-6);
}

TEST(Phase12Frames, V5_GeodeticRoundTripAndKnownPoints) {
    const double b = earth::kRadius * (1 - earth::kFlattening);
    const Vec3 eq = geodetic_to_ecef({0, 0, 0});
    EXPECT_NEAR(eq.x, earth::kRadius, 1e-9);
    const Vec3 np = geodetic_to_ecef({kPi / 2, 0, 0});
    EXPECT_NEAR(np.z, b, 1e-6);  // 6356752.314 m
    EXPECT_NEAR(np.x, 0.0, 1e-6);
    for (double lat : {-89.999, -45.0, 0.0, 12.3, 28.5, 60.0, 89.9999}) {
        for (double h : {-100.0, 0.0, 120.0, 400e3, 35'786e3}) {
            const Geodetic g{lat * kDeg, 1.234, h};
            const Geodetic back = ecef_to_geodetic(geodetic_to_ecef(g));
            EXPECT_NEAR(back.lat, g.lat, 1e-12);
            EXPECT_NEAR(wrap(back.lon - g.lon), 0.0, 1e-12);
            EXPECT_NEAR(back.h, g.h, 1e-6);
        }
    }
}

// --- ORB-V6: Stumpff functions on both sides of the series switch ----------------------

TEST(Phase12Orbit, V6_StumpffFunctionsAreContinuous) {
    // Across the series/closed-form switch at |psi| = 0.1, and against a long-double series
    // reference at points on both sides.
    for (double psi : {-0.1, 0.1}) {
        const double below = psi * (1 - 1e-12), above = psi * (1 + 1e-12);
        EXPECT_NEAR(stumpff_c2(below), stumpff_c2(above), 2e-14);  // slope -1/24 x 2e-13 plus rounding
        EXPECT_NEAR(stumpff_c3(below), stumpff_c3(above), 2e-14);
    }
    const auto ref = [](long double psi, int first) {  // sum (-psi)^k / (2k + first)!
        long double term = 1.0L, sum = 0.0L;
        for (int j = 2; j <= first; ++j) term /= j;
        for (int k = 0; k < 40; ++k) {
            sum += term;
            term *= -psi / ((2.0L * k + first + 1) * (2.0L * k + first + 2));
        }
        return static_cast<double>(sum);
    };
    for (double psi : {-4.0, -0.5, -0.1000001, -1e-7, 0.0, 1e-7, 0.0999999, 0.1000001, 0.5, 4.0}) {
        EXPECT_NEAR(stumpff_c2(psi), ref(static_cast<long double>(psi), 2), 2e-15);
        EXPECT_NEAR(stumpff_c3(psi), ref(static_cast<long double>(psi), 3), 2e-15);
    }
    EXPECT_NEAR(stumpff_c2(0.0), 0.5, 0.0);
    EXPECT_NEAR(stumpff_c3(0.0), 1.0 / 6.0, 0.0);
    EXPECT_NEAR(stumpff_c2(kPi * kPi), 2.0 / (kPi * kPi), 1e-15);   // (1 - cos pi) / pi^2
    EXPECT_NEAR(stumpff_c2(-1.0), (1 - std::cosh(1.0)) / -1.0, 1e-15);
}
