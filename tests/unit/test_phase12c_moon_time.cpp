// Phase 12c: time scales, the analytic Moon and gravity level G2 (decisions F2, F3, F4;
// verification GRAV-V1, GRAV-V2 (bounded, against JPL Horizons), GRAV-V4, F4 time tests).
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "orbit/constants.hpp"
#include "orbit/cr3bp.hpp"
#include "orbit/elements.hpp"
#include "orbit/moon.hpp"
#include "orbit/propagator.hpp"
#include "orbit/time.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;
namespace ts = vtvl::orbit::timescale;
constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;
constexpr double kDay = 86400.0;

double dist(const Vec3& a, const Vec3& b) { return vtvl::core::norm(a - b); }

template <class F>
bool throws(F&& f) {
    try {
        f();
    } catch (const std::exception&) {
        return true;
    }
    return false;
}

double declination(const Vec3& r) { return std::asin(r.z / vtvl::core::norm(r)); }

double max_declination_in_year(int year) {
    const double t0 = ts::tt_from_utc({year, 1, 1, 0, 0, 0.0});
    double m = 0.0;
    for (int h = 0; h < 366 * 24; h += 2) m = std::max(m, std::abs(declination(moon::position(t0 + h * 3600.0))));
    return m;
}

}  // namespace

// --- F4: time scales ------------------------------------------------------------------

TEST(Phase12cTime, J2000IsNoonTTAndUtcLagsBy64Point184Seconds) {
    // J2000.0 = 2000-01-01 12:00:00 TT; TAI - UTC was 32 s, TT - TAI is 32.184 s.
    EXPECT_NEAR(ts::tt_from_utc({2000, 1, 1, 11, 58, 55.816}), 0.0, 1e-9);
    EXPECT_NEAR(ts::tt_from_utc({2000, 1, 1, 12, 0, 0.0}), 64.184, 1e-9);
    EXPECT_TRUE(ts::days_from_2000(2000, 1, 1) == 0);
    EXPECT_TRUE(ts::days_from_2000(2000, 3, 1) == 60);    // 2000 is a leap year
    EXPECT_TRUE(ts::days_from_2000(2100, 3, 1) == 36584);  // 2100 is not
    EXPECT_TRUE(ts::days_from_2000(1999, 12, 31) == -1);
}

TEST(Phase12cTime, LeapSecondTableAndTheLastLeapSecond) {
    EXPECT_TRUE(ts::tai_minus_utc(1972, 1, 1) == 10);
    EXPECT_TRUE(ts::tai_minus_utc(1972, 6, 30) == 10);
    EXPECT_TRUE(ts::tai_minus_utc(1972, 7, 1) == 11);
    EXPECT_TRUE(ts::tai_minus_utc(1999, 6, 1) == 32);
    EXPECT_TRUE(ts::tai_minus_utc(2016, 12, 31) == 36);
    EXPECT_TRUE(ts::tai_minus_utc(2017, 1, 1) == 37);
    EXPECT_TRUE(ts::tai_minus_utc(2026, 11, 23) == 37);
    EXPECT_TRUE(throws([] { (void)ts::tai_minus_utc(1971, 12, 31); }));
    EXPECT_TRUE(throws([] { (void)ts::tai_minus_utc(2027, 6, 28); }));  // the list's expiry
    EXPECT_TRUE(ts::tai_minus_utc(2030, 1, 1, true) == 37);
    // 2016-12-31 23:59:59 -> 23:59:60 -> 2017-01-01 00:00:00: two SI seconds in total.
    const double a = ts::tt_from_utc({2016, 12, 31, 23, 59, 59.0});
    const double b = ts::tt_from_utc({2016, 12, 31, 23, 59, 60.0});
    const double c = ts::tt_from_utc({2017, 1, 1, 0, 0, 0.0});
    EXPECT_NEAR(b - a, 1.0, 1e-9);
    EXPECT_NEAR(c - a, 2.0, 1e-9);
    // TT - UTC = 69.184 s now.
    const double tt = ts::tt_from_utc({2026, 11, 23, 0, 0, 0.0});
    EXPECT_NEAR(tt - (static_cast<double>(ts::days_from_2000(2026, 11, 23)) * kDay - 43200.0), 69.184, 1e-6);
}

TEST(Phase12cTime, UtcRoundTripIncludingInsideALeapSecond) {
    const std::array<ts::UtcDate, 6> dates{{{1972, 1, 1, 0, 0, 0.0},
                                            {1999, 12, 31, 23, 59, 59.5},
                                            {2016, 12, 31, 23, 59, 60.25},
                                            {2017, 1, 1, 0, 0, 0.0},
                                            {2024, 2, 29, 13, 14, 15.125},
                                            {2026, 11, 23, 17, 30, 0.0}}};
    for (const auto& u : dates) {
        const ts::UtcDate back = ts::utc_from_tt(ts::tt_from_utc(u));
        EXPECT_TRUE(back.year == u.year && back.month == u.month && back.day == u.day);
        EXPECT_TRUE(back.hour == u.hour && back.minute == u.minute);
        EXPECT_NEAR(back.second, u.second, 1e-6);
    }
    EXPECT_TRUE(ts::format_utc({2016, 12, 31, 23, 59, 60.25}) == "2016-12-31T23:59:60.250Z");
    EXPECT_TRUE(throws([] { (void)ts::tt_from_utc({2026, 4, 31, 0, 0, 0.0}); }));  // 31 April
    EXPECT_TRUE(throws([] { (void)ts::tt_from_utc({2026, 2, 29, 0, 0, 0.0}); }));
}

TEST(Phase12cTime, EarthRotationAngle) {
    // ERA(J2000.0 UT1) = 0.7790572732640 rev; it gains 0.00273781191135448 rev per UT1 day.
    EXPECT_NEAR(ts::earth_rotation_angle({2000, 1, 1, 12, 0, 0.0}), 2 * kPi * 0.7790572732640, 1e-12);
    const double a = ts::earth_rotation_angle({2026, 11, 23, 0, 0, 0.0});
    const double b = ts::earth_rotation_angle({2026, 11, 24, 0, 0, 0.0});
    EXPECT_NEAR(std::remainder(b - a - 2 * kPi * 0.00273781191135448, 2 * kPi), 0.0, 1e-10);
    // Consistent with the rotation rate used for ECI/ECEF (7.292115e-5 rad/s) to 1.2e-7 relative.
    EXPECT_NEAR(2 * kPi * 1.00273781191135448 / kDay, earth::kRotationRate, 1e-14 * 1e5);
}

// --- F3: the analytic Moon ------------------------------------------------------------

TEST(Phase12cMoon, ShapeOfThePrecessingEllipse) {
    const moon::MeanOrbit o;
    // Distance depends only on the mean anomaly: equal after one anomalistic period.
    const double node_rate = -2 * kPi / (o.node_period_years * 365.25 * kDay);
    const double argp_rate = 2 * kPi / (o.apsis_period_years * 365.25 * kDay);
    const double m_rate = 2 * kPi / (o.period_days * kDay) - node_rate - argp_rate;
    const double anomalistic = 2 * kPi / m_rate;
    EXPECT_NEAR(anomalistic / kDay, 27.55, 0.01);  // derived, not an input
    for (double t : {0.0, 3.3e7, 8.5e8}) {
        EXPECT_NEAR(vtvl::core::norm(moon::position(t + anomalistic)), vtvl::core::norm(moon::position(t)), 1e-3);
    }
    // Perigee and apogee bound the distance.
    double rmin = 1e12, rmax = 0;
    for (int h = 0; h < 30 * 24; ++h) {
        const double r = vtvl::core::norm(moon::position(h * 3600.0));
        rmin = std::min(rmin, r);
        rmax = std::max(rmax, r);
    }
    EXPECT_NEAR(rmin, o.a * (1 - o.e), 50e3);
    EXPECT_NEAR(rmax, o.a * (1 + o.e), 50e3);
    // Velocity is the derivative of position (central difference over +-50 s: truncation
    // about 1e-6 m/s, round-off about 1e-7 m/s at t = 1e8 s).
    const State s = moon::state(1.0e8);
    const Vec3 fd = (moon::position(1.0e8 + 50.0) - moon::position(1.0e8 - 50.0)) / 100.0;
    EXPECT_LT(dist(s.v, fd), 1e-5);
    EXPECT_NEAR(vtvl::core::norm(s.v), 1020.0, 80.0);  // about 1 km/s
}

TEST(Phase12cMoon, LunarStandstillsFallInTheRightYears) {
    // The node regresses through the equinox every 18.6 years: the Moon's declination then
    // ranges to epsilon + i = 28.6 deg (major standstill: 2006, 2025) or only to
    // epsilon - i = 18.3 deg (minor standstill: 2015). An independent check on the node's
    // epoch value, its rate, and the ecliptic-to-equator rotation.
    EXPECT_GT(max_declination_in_year(2025), 28.3 * kDeg);
    EXPECT_GT(max_declination_in_year(2006), 28.3 * kDeg);
    EXPECT_LT(max_declination_in_year(2015), 18.7 * kDeg);
    EXPECT_LT(max_declination_in_year(2025), 28.61 * kDeg);
}

TEST(Phase12cMoon, GravV2_WithinStatedBoundOfJplHorizons) {
    // JPL Horizons, Moon (301) relative to Earth (399) body centre, ICRF, DE441, geometric, at
    // TDB JD 2451545.0, 2460676.5, 2461367.5 (retrieved 2026-11-23). The analytic Moon is
    // expected to miss by thousands of km (no periodic perturbations); this pins the bound so a
    // regression (wrong epoch, rate, frame or sign) cannot pass unseen.
    struct Ref {
        double jd;
        Vec3 r_km;
    };
    const std::array<Ref, 3> refs{{{2451545.0, {-2.916083841877129E+05, -2.667168338540655E+05, -7.610248730658794E+04}},
                                   {2460676.5, {1.520523605713538E+05, -3.078236314310748E+05, -1.668798858747519E+05}},
                                   {2461367.5, {2.880933528645971E+05, 1.937645770514130E+05, 1.174503644189951E+05}}}};
    for (const auto& ref : refs) {
        const Vec3 r = moon::position((ref.jd - 2451545.0) * kDay);
        const Vec3 h = 1e3 * ref.r_km;
        const double angle = std::acos(vtvl::core::dot(r, h) / (vtvl::core::norm(r) * vtvl::core::norm(h)));
        EXPECT_LT(angle, 3.5 * kDeg);  // measured 0.53, 2.90, 1.75 deg
        EXPECT_LT(std::abs(vtvl::core::norm(r) - vtvl::core::norm(h)), 10'000e3);  // measured 2.4, 1.3, 6.6 thousand km
    }
}

// --- F2: gravity level G2 ------------------------------------------------------------

TEST(Phase12cGravity, GravV1_MoonTermIsTheTidalAccelerationNearTheEarth) {
    // For |r| << |r_M| the Moon's term reduces to the tidal acceleration
    //   mu_M / d^3 (3 (r . d_hat) d_hat - r),  relative error O(|r|/d).
    GravityModel g2;
    g2.kind = Gravity::EarthMoon;
    GravityModel g1;
    const double t = 1.234e8;
    const Vec3 rm = moon::position(t);
    const double d = vtvl::core::norm(rm);
    const Vec3 dh = rm / d;
    for (const Vec3& r : {Vec3{42'164e3, 0, 0}, Vec3{0, 30'000e3, 20'000e3}, 7'000e3 * dh}) {
        const Vec3 moon_term = gravity_acceleration(g2, r, t) - gravity_acceleration(g1, r, t);
        const Vec3 tidal = moon::kGm / (d * d * d) * (3 * vtvl::core::dot(r, dh) * dh - r);
        EXPECT_LT(dist(moon_term, tidal), 4 * vtvl::core::norm(r) / d * vtvl::core::norm(tidal));
    }
    // Near the Moon the direct pull dominates: 2000 km above it, ~ mu_M / d^2 toward the Moon.
    const Vec3 near = rm - 3'737e3 * dh;  // 1737 km radius + 2000 km
    const Vec3 a = gravity_acceleration(g2, near, t) - gravity_acceleration(g1, near, t);
    EXPECT_NEAR(vtvl::core::dot(a, dh), moon::kGm / (3'737e3 * 3'737e3), 0.01 * moon::kGm / (3'737e3 * 3'737e3));
}

TEST(Phase12cGravity, GravV4_CircularMoonReproducesTheCr3bp) {
    // With the Moon on a circle (e = 0, no precession, n^2 = (mu_E + mu_M)/a^3), the
    // Earth-centred G0 + Moon equations are the CR3BP. Map a CR3BP state to ECI, fly both, compare.
    moon::MeanOrbit circ;
    circ.e = 0.0;
    circ.node_period_years = 0.0;
    circ.apsis_period_years = 0.0;
    const double mu_e = earth::kMu, mu_m = moon::kGm, a = circ.a;
    const double n = std::sqrt((mu_e + mu_m) / (a * a * a));
    circ.period_days = 2 * kPi / n / kDay;
    GravityModel g;
    g.kind = Gravity::EarthMoon;
    g.j2 = 0.0;  // G0 + Moon
    g.moon = circ;
    const double mu = mu_m / (mu_e + mu_m);

    // Rotating axes at time t: x toward the Moon, z along the Moon's orbit normal.
    const auto axes = [&](double t, Vec3& ex, Vec3& ey, Vec3& ez) {
        const State m = moon::state(t, circ);
        ex = vtvl::core::normalized(m.r);
        ez = vtvl::core::normalized(vtvl::core::cross(m.r, m.v));
        ey = vtvl::core::cross(ez, ex);
    };
    const auto to_eci = [&](const cr3bp::State6& s, double t) {
        Vec3 ex, ey, ez;
        axes(t, ex, ey, ez);
        const Vec3 rr{(s[0] + mu) * a, s[1] * a, s[2] * a};  // geocentric, rotating axes
        const Vec3 vr{s[3] * a * n, s[4] * a * n, s[5] * a * n};
        const Vec3 vin = vr + vtvl::core::cross(Vec3{0, 0, n}, rr);
        return State{rr.x * ex + rr.y * ey + rr.z * ez, vin.x * ex + vin.y * ey + vin.z * ez};
    };
    IntegrationOptions opt;
    opt.atol = 1e-6;
    const cr3bp::State6 s0{0.5, 0.0, 0.02, 0.0, 0.5, 0.01};
    const double tau = 2.0;  // 8.7 days
    IntegrationOptions copt;
    copt.atol = 1e-13;
    const auto c = cr3bp::propagate(mu, s0, 0.0, tau, copt);
    ASSERT_TRUE(c.ok);
    const auto e = propagate(to_eci(s0, 0.0), 0.0, tau / n, g, opt);
    ASSERT_TRUE(e.ok);
    const State expect = to_eci(c.y, tau / n);
    EXPECT_LT(dist(e.state.r, expect.r), 50.0);  // metres, after 8.7 days at 0.5 lunar distances
    EXPECT_LT(dist(e.state.v, expect.v), 1e-4);
}

TEST(Phase12cGravity, G2PerturbsAGeostationaryOrbit) {
    // Over a day the Moon moves a GEO satellite by kilometres (inclination pumping), while G1
    // and G2 agree near LEO to within a few metres per orbit: the third body matters where it
    // should.
    GravityModel g1, g2;
    g2.kind = Gravity::EarthMoon;
    g2.epoch_tdb_s = ts::tt_from_utc({2026, 11, 23, 0, 0, 0.0});
    const State geo = elements_to_state({42'164e3, 0.0, 0.0, 0.0, 0.0, 0.0}, earth::kMu);
    const auto a1 = propagate(geo, 0.0, kDay, g1);
    const auto a2 = propagate(geo, 0.0, kDay, g2);
    ASSERT_TRUE(a1.ok && a2.ok);
    EXPECT_GT(dist(a1.state.r, a2.state.r), 1'000.0);
    EXPECT_LT(dist(a1.state.r, a2.state.r), 50'000.0);
    const State leo = elements_to_state({earth::kRadius + 400e3, 0.0, 51.6 * kDeg, 0.0, 0.0, 0.0}, earth::kMu);
    const auto l1 = propagate(leo, 0.0, 5'554.0, g1);
    const auto l2 = propagate(leo, 0.0, 5'554.0, g2);
    EXPECT_LT(dist(l1.state.r, l2.state.r), 20.0);
}
