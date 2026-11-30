// DC-5b (docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-03, DC5-08): the TLI as a finite, throttled burn.
// Python reference: python/tests/test_dc5b_burn.py (independent mass ODE and SciPy G3 re-flight).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "orbit/freereturn.hpp"
#include "orbit/time.hpp"
#include "orbit/tliburn.hpp"

namespace {

using vtvl::core::Vec3;
namespace tb = vtvl::orbit::tliburn;
namespace fr = vtvl::orbit::freereturn;
namespace ts = vtvl::orbit::timescale;
constexpr double kG0 = 9.80665;
constexpr double kM0 = 155'526.0844283146;   // the no-payload spacecraft at insertion (DC-4a, DC-5a)

}  // namespace

TEST(DC5TliBurn, ProfilePhasesFollowTheThrottleLaw) {
    const tb::Engine e;
    const tb::Profile p = tb::profile(e, kM0, 3152.0);
    const double a = e.accel_limit_g * kG0;
    // Full throttle until F / m reaches the limit, then the limit held; the floor is not reached here.
    EXPECT_NEAR(p.m1, e.thrust_n / a, 1e-6);
    EXPECT_NEAR(p.t1, (kM0 - p.m1) / e.mdot(), 1e-9);
    EXPECT_NEAR(p.t2, p.t_burn, 1e-12);
    EXPECT_NEAR(tb::throttle(e, p, 0.5 * p.t1), 1.0, 0.0);
    EXPECT_NEAR(tb::throttle(e, p, p.t1 + 1e-9), 1.0, 1e-9);                     // continuous at the switch
    const double tm = 0.5 * (p.t1 + p.t_burn);
    EXPECT_NEAR(tb::throttle(e, p, tm) * e.thrust_n / tb::mass(e, p, tm), a, 1e-9);   // 4 g held
    // The rocket equation: dv at cutoff, mass and propellant.
    EXPECT_NEAR(tb::achieved_dv(e, p, p.t_burn), 3152.0, 1e-9);
    EXPECT_NEAR(p.m_end, kM0 * std::exp(-3152.0 / e.ve()), 1e-6);
    EXPECT_NEAR(p.propellant, kM0 - p.m_end, 1e-9);
    EXPECT_TRUE(tb::throttle(e, p, -1.0) == 0.0 && tb::throttle(e, p, p.t_burn + 1.0) == 0.0);
}

TEST(DC5TliBurn, ShortAndLongBurnsUseTheirPhases) {
    const tb::Engine e;
    const tb::Profile s = tb::profile(e, kM0, 100.0);   // inside the full-throttle phase
    EXPECT_NEAR(s.t_burn, (kM0 - kM0 * std::exp(-100.0 / e.ve())) / e.mdot(), 1e-9);
    EXPECT_NEAR(s.t1, s.t_burn, 1e-12);
    const tb::Profile l = tb::profile(e, kM0, 7000.0);  // reaches the minimum-throttle floor
    const double m_floor = e.thrust_n * e.throttle_min / (e.accel_limit_g * kG0);
    EXPECT_NEAR(l.m2, m_floor, 1e-6);
    EXPECT_TRUE(l.t_burn > l.t2);
    EXPECT_NEAR(tb::throttle(e, l, 0.5 * (l.t2 + l.t_burn)), e.throttle_min, 0.0);
    EXPECT_NEAR(tb::achieved_dv(e, l, l.t_burn), 7000.0, 1e-8);
    EXPECT_NEAR(l.m_end, kM0 * std::exp(-7000.0 / e.ve()), 1e-6);
}

TEST(DC5TliBurn, InvalidInputsAreRefused) {
    tb::Engine e;
    bool threw = false;
    try { (void)tb::profile(e, kM0, -1.0); } catch (const std::invalid_argument&) { threw = true; }
    EXPECT_TRUE(threw);
    threw = false;
    e.throttle_min = 0.0;
    try { (void)tb::profile(e, kM0, 10.0); } catch (const std::invalid_argument&) { threw = true; }
    EXPECT_TRUE(threw);
}

// Without gravity the flown burn changes the velocity by exactly the commanded vector.
TEST(DC5TliBurn, GravityFreeBurnDeliversTheCommandedVector) {
    vtvl::orbit::GravityModel g;
    g.kind = vtvl::orbit::Gravity::PointMass;
    g.mu = 0.0;
    const tb::Engine e;
    const Vec3 w{1800.0, -2400.0, 1200.0};
    const vtvl::orbit::State s{{7.0e6, 1.0e5, -2.0e5}, {100.0, 7500.0, 20.0}};
    vtvl::orbit::IntegrationOptions opt;
    const tb::Flown f = tb::fly(g, e, s, kM0, w, opt);
    ASSERT_TRUE(f.ok);
    const Vec3 dv = f.end.v - f.start.v;
    EXPECT_NEAR(vtvl::core::norm(dv - w), 0.0, 1e-6);
    EXPECT_NEAR(f.t_cutoff - f.t_ignition, f.profile.t_burn, 1e-12);
    EXPECT_NEAR(f.t_ignition, -0.5 * f.profile.t_burn, 1e-12);
    // Centred: the coast back to ignition at the initial velocity.
    EXPECT_NEAR(vtvl::core::norm(f.start.r - (s.r + f.t_ignition * s.v)), 0.0, 1e-6);
}

// The Phase 13 design flown as a finite burn (G2): it converges on the same targets with a small loss.
TEST(DC5TliBurn, Phase13DesignAsAFiniteBurnConverges) {
    fr::Spec spec;
    spec.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc({2027, 1, 10, 0, 0, 0.0}));
    const fr::Design p13 = fr::design(spec);
    ASSERT_TRUE(p13.converged);
    const tb::Design d = tb::design(spec, p13.park, kM0, p13.dv);
    std::printf("DC5TliBurn: %s, loss %.6f m/s, burn %.3f s\n", d.message.c_str(), d.finite_loss, d.burn.profile.t_burn);
    ASSERT_TRUE(d.burn.ok);
    EXPECT_NEAR(d.analysis.perilune.altitude, spec.perilune_altitude, 1.0);
    ASSERT_TRUE(d.analysis.entry.reached);
    EXPECT_NEAR(d.analysis.entry.fpa_deg, spec.entry_fpa_deg, 1e-6);
    EXPECT_TRUE(d.finite_loss > 0.0 && d.finite_loss < 5.0);   // measured about 1.2 m/s in G3 (DC-5b report)
    EXPECT_NEAR(d.burn.profile.t_burn, 80.7, 1.0);
}

// The throttle at the cutoff, when the cutoff lies on the end of the hold phase, is the hold value, not the floor.
TEST(DC5TliBurn, ThrottleAtACutoffOnAPhaseBoundaryIsTheLawsValue) {
    const tb::Engine e;
    const tb::Profile p = tb::profile(e, kM0, 3152.0);
    ASSERT_TRUE(p.t2 == p.t_burn);
    const double expect = e.accel_limit_g * kG0 * p.m_end / e.thrust_n;   // 0.46 here, above the 0.40 floor
    EXPECT_TRUE(expect > e.throttle_min);
    EXPECT_NEAR(tb::throttle(e, p, p.t_burn), expect, 1e-12);
    EXPECT_NEAR(tb::throttle(e, p, p.t1), 1.0, 1e-12);
}
