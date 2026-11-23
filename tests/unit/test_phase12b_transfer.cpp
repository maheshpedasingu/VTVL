// Phase 12b: transfer design and the restricted three-body problem (decisions F2, F10;
// verification ORB-V7, ORB-V8, ORB-V9). Python cross-checks: python/tests/test_orbit.py.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "orbit/constants.hpp"
#include "orbit/cr3bp.hpp"
#include "orbit/elements.hpp"
#include "orbit/kepler.hpp"
#include "orbit/propagator.hpp"
#include "orbit/transfer.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;
constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;
const double kMu = earth::kMu;

double dist(const Vec3& a, const Vec3& b) { return vtvl::core::norm(a - b); }

GravityModel point_mass() {
    GravityModel g;
    g.kind = Gravity::PointMass;
    return g;
}

template <class F>
bool throws(F&& f) {
    try {
        f();
    } catch (const std::exception&) {
        return true;
    }
    return false;
}

}  // namespace

// --- ORB-V7: Hohmann transfer ----------------------------------------------------------

TEST(Phase12bTransfer, V7_HohmannMatchesVisVivaAndHalfThePeriod) {
    const double r1 = earth::kRadius + 400e3, r2 = 42'164e3;
    const Hohmann h = hohmann(r1, r2, kMu);
    const double a = 0.5 * (r1 + r2);
    // Independent route: vis-viva v^2 = mu (2/r - 1/a) at each end, minus the circular speed.
    EXPECT_NEAR(h.dv1, std::sqrt(kMu * (2 / r1 - 1 / a)) - std::sqrt(kMu / r1), 1e-9 * h.dv1);
    EXPECT_NEAR(h.dv2, std::sqrt(kMu / r2) - std::sqrt(kMu * (2 / r2 - 1 / a)), 1e-9 * h.dv2);
    EXPECT_NEAR(h.time_s, 0.5 * 2 * kPi * std::sqrt(a * a * a / kMu), 1e-12 * h.time_s);
    // Downward transfer: both burns retrograde (negative), same magnitudes reversed.
    const Hohmann d = hohmann(r2, r1, kMu);
    EXPECT_NEAR(d.dv1, -h.dv2, 1e-9);
    EXPECT_NEAR(d.dv2, -h.dv1, 1e-9);
    EXPECT_TRUE(throws([&] { (void)hohmann(-1.0, r2, kMu); }));
}

TEST(Phase12bTransfer, V7_FlownHohmannArrivesCircularAtTheTargetRadius) {
    const double r1 = earth::kRadius + 400e3, r2 = 42'164e3;
    const Hohmann h = hohmann(r1, r2, kMu);
    const double inc = 28.5 * kDeg;
    State s = elements_to_state({r1, 0.0, inc, 0.4, 0.0, 1.0}, kMu);
    s.v += h.dv1 * vtvl::core::normalized(s.v);  // first burn, along the velocity
    const auto arc = propagate(s, 0.0, h.time_s, point_mass());
    ASSERT_TRUE(arc.ok);
    const double r = vtvl::core::norm(arc.state.r);
    EXPECT_NEAR(r, r2, 1e-6 * r2);
    EXPECT_LT(std::abs(vtvl::core::dot(arc.state.r, arc.state.v)) / (r * vtvl::core::norm(arc.state.v)), 1e-8);
    State fin = arc.state;
    fin.v += h.dv2 * vtvl::core::normalized(fin.v);  // second burn
    const auto o = state_to_elements(fin.r, fin.v, kMu);
    EXPECT_LT(o.el.e, 1e-7);
    EXPECT_NEAR(o.el.a, r2, 1e-6 * r2);
    EXPECT_NEAR(o.el.i, inc, 1e-10);
}

// --- ORB-V8: Lambert's problem ---------------------------------------------------------

TEST(Phase12bTransfer, V8_LambertRecoversThePropagatedArc) {
    struct Case {
        OrbitalElements el;
        double tof;
        bool prograde;
    };
    const std::vector<Case> cases = {
        {{8'000e3, 0.1, 30 * kDeg, 0.5, 0.3, 0.2}, 2'000.0, true},          // short way, elliptic
        {{8'000e3, 0.1, 30 * kDeg, 0.5, 0.3, 0.2}, 5'500.0, true},          // long way (> 180 deg)
        {{24'396e3, 0.7306, 28.5 * kDeg, 1.0, 3.0, -0.3}, 15'000.0, true},  // GTO, through perigee
        {{-30'000e3, 1.4, 10 * kDeg, 2.0, 1.0, -1.0}, 8'000.0, true},       // hyperbolic
        {{9'000e3, 0.2, 150 * kDeg, 1.0, 2.0, 0.5}, 3'000.0, false},        // retrograde orbit
        {{7'000e3, 0.0, 0.0, 0.0, 0.0, 0.0}, 1'000.0, true},                // circular equatorial
    };
    for (const auto& c : cases) {
        const State s0 = elements_to_state(c.el, kMu);
        const State s1 = kepler_propagate(s0, c.tof, kMu);
        const auto sol = lambert(s0.r, s1.r, c.tof, kMu, c.prograde);
        EXPECT_LT(dist(sol.v1, s0.v), 1e-6);
        EXPECT_LT(dist(sol.v2, s1.v), 1e-6);
    }
}

TEST(Phase12bTransfer, V8_LambertArcReachesTheTargetWhenFlown) {
    // A GEO rendezvous-like geometry: LEO position to a point 120 deg ahead at GEO, 5 hours.
    const Vec3 r1{earth::kRadius + 400e3, 0, 0};
    const Vec3 r2 = 42'164e3 * Vec3{std::cos(120 * kDeg), std::sin(120 * kDeg), 0.05};
    const double tof = 5 * 3600.0;
    const auto sol = lambert(r1, r2, tof, kMu);
    const auto flown = propagate({r1, sol.v1}, 0.0, tof, point_mass());
    ASSERT_TRUE(flown.ok);
    EXPECT_LT(dist(flown.state.r, r2), 1e-2);
    EXPECT_LT(dist(flown.state.v, sol.v2), 1e-5);
}

TEST(Phase12bTransfer, V8_MultiRevolutionIsFlaggedNotSolved) {
    // For a time longer than the original orbit's period the zero-revolution solver returns a
    // different (zero-revolution, larger) arc, not the original multi-revolution one. That arc
    // is valid; recovering the original needs a multi-revolution solver (not implemented).
    const State s0 = elements_to_state({7'500e3, 0.05, 40 * kDeg, 0.1, 0.2, 0.3}, kMu);
    const double period = 2 * kPi * std::sqrt(7'500e3 * 7'500e3 * 7'500e3 / kMu);
    const double tof = 1.3 * period;
    const State s1 = kepler_propagate(s0, tof, kMu);
    const auto sol = lambert(s0.r, s1.r, tof, kMu);
    EXPECT_GT(dist(sol.v1, s0.v), 1.0);  // not the original orbit
    const State check = kepler_propagate({s0.r, sol.v1}, tof, kMu);
    EXPECT_LT(dist(check.r, s1.r), 1e-2);  // but a correct transfer
}

TEST(Phase12bTransfer, V8_DegenerateInputsAreRefused) {
    const Vec3 r1{7'000e3, 0, 0};
    EXPECT_TRUE(throws([&] { (void)lambert(r1, Vec3{-8'000e3, 0, 0}, 3'000.0, kMu); }));  // 180 deg
    EXPECT_TRUE(throws([&] { (void)lambert(r1, Vec3{8'000e3, 0, 0}, 3'000.0, kMu); }));   // 0 deg
    EXPECT_TRUE(throws([&] { (void)lambert(r1, Vec3{0, 8'000e3, 0}, 0.0, kMu); }));       // no time
    EXPECT_FALSE(throws([&] { (void)lambert(r1, Vec3{0, 8'000e3, 0}, 3'000.0, kMu); }));
}

// --- ORB-V9: circular restricted three-body problem ------------------------------------

TEST(Phase12bCr3bp, V9_JacobiConstantIsConservedOverAMonthAndAHalf) {
    const double mu = cr3bp::kEarthMoonMu;
    IntegrationOptions opt;
    opt.atol = 1e-12;
    // A distant prograde orbit around the Earth reaching toward the Moon, and a 3-D state.
    for (const cr3bp::State6& s0 : {cr3bp::State6{0.5, 0, 0, 0, 0.5, 0}, cr3bp::State6{-0.3, 0.2, 0.1, 0.4, -1.1, 0.2}}) {
        const double c0 = cr3bp::jacobi(mu, s0);
        const auto r = cr3bp::propagate(mu, s0, 0.0, 10.0, opt);  // 10 units = 43.4 days
        ASSERT_TRUE(r.ok);
        EXPECT_LT(std::abs(cr3bp::jacobi(mu, r.y) - c0), 1e-10 * std::abs(c0));
    }
}

TEST(Phase12bCr3bp, V9_LagrangePointsAreEquilibria) {
    const double mu = cr3bp::kEarthMoonMu;
    const auto p = cr3bp::lagrange_points(mu);
    EXPECT_LT(p.l3, -mu);
    EXPECT_TRUE(-mu < p.l1 && p.l1 < 1 - mu);
    EXPECT_GT(p.l2, 1 - mu);
    for (const cr3bp::State6& s : {cr3bp::State6{p.l1, 0, 0, 0, 0, 0}, cr3bp::State6{p.l2, 0, 0, 0, 0, 0},
                                   cr3bp::State6{p.l3, 0, 0, 0, 0, 0}, cr3bp::State6{p.l45_x, p.l45_y, 0, 0, 0, 0},
                                   cr3bp::State6{p.l45_x, -p.l45_y, 0, 0, 0, 0}}) {
        const auto d = cr3bp::derivative(mu, s);
        for (double v : d) EXPECT_NEAR(v, 0.0, 2e-15);
    }
    // Hill-sphere theory: L1, L2 at 1 - mu -+ r_H to first order, r_H = (mu/3)^(1/3); the
    // second-order term is r_H^2 / 3 (Szebehely-style expansion), checked to its size.
    const double rh = std::cbrt(mu / 3);
    EXPECT_NEAR(1 - mu - p.l1, rh - rh * rh / 3, 2 * rh * rh * rh);
    EXPECT_NEAR(p.l2 - (1 - mu), rh + rh * rh / 3, 2 * rh * rh * rh);
    EXPECT_NEAR(p.l3, -1 - 5 * mu / 12, 2 * mu * mu);
    // L4 stays put when propagated (it is linearly stable for mu < 0.0385). The round-off
    // residual of the equilibrium (about 1e-16) and the integration tolerance set the drift,
    // so the tolerance here is tighter than the default.
    IntegrationOptions opt;
    opt.atol = 1e-13;
    const auto r = cr3bp::propagate(mu, {p.l45_x, p.l45_y, 0, 0, 0, 0}, 0.0, 20.0, opt);
    ASSERT_TRUE(r.ok);
    EXPECT_LT(std::hypot(r.y[0] - p.l45_x, r.y[1] - p.l45_y), 1e-12);
}

TEST(Phase12bCr3bp, V9_MirrorSymmetryInTime) {
    // If s(t) is a solution, so is (x, -y, z, -vx, vy, -vz)(-t): flying forward then running
    // the mirrored end state forward returns the mirror of the start.
    const double mu = cr3bp::kEarthMoonMu;
    IntegrationOptions opt;
    opt.atol = 1e-13;
    const cr3bp::State6 s0{0.8, 0.1, 0.05, 0.1, 0.3, -0.05};
    const auto fwd = cr3bp::propagate(mu, s0, 0.0, 2.0, opt);
    ASSERT_TRUE(fwd.ok);
    const cr3bp::State6 m{fwd.y[0], -fwd.y[1], fwd.y[2], -fwd.y[3], fwd.y[4], -fwd.y[5]};
    const auto back = cr3bp::propagate(mu, m, 0.0, 2.0, opt);
    ASSERT_TRUE(back.ok);
    const cr3bp::State6 expect{s0[0], -s0[1], s0[2], -s0[3], s0[4], -s0[5]};
    for (std::size_t k = 0; k < 6; ++k) EXPECT_NEAR(back.y[k], expect[k], 1e-9);
}

TEST(Phase12bCr3bp, V9_TwoBodyLimitWhenTheMoonIsMassless) {
    // mu -> 0: a circular orbit of radius r about the origin has inertial speed r^(-1/2); in
    // the rotating frame its angular rate is r^(-3/2) - 1. After time t it must sit at the angle
    // (r^(-3/2) - 1) t.
    const double r0 = 0.4, t = 3.0;
    const double w = std::pow(r0, -1.5) - 1.0;
    IntegrationOptions opt;
    opt.atol = 1e-13;
    const auto res = cr3bp::propagate(0.0, {r0, 0, 0, 0, r0 * w, 0}, 0.0, t, opt);
    ASSERT_TRUE(res.ok);
    EXPECT_NEAR(res.y[0], r0 * std::cos(w * t), 1e-11);
    EXPECT_NEAR(res.y[1], r0 * std::sin(w * t), 1e-11);
    EXPECT_TRUE(throws([] { (void)cr3bp::lagrange_points(0.6); }));
}
