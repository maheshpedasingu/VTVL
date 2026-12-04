// DC-3a stage 2 (docs/specs/DC3A_STAGE2_PLAN_TRACKING.md, S2-01, S2-02, S2-06): the planned landing burn and its
// tracking law. The flight of the real plans against the Python replay (S2-06 c) is tested from Python
// (python/tests/test_dc3a_stage2.py). Every value here is a hypothetical test value.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

#include "orbit/booster6dof_guided.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;

constexpr double kDeg = std::numbers::pi / 180.0;

double ang(const Vec3& a, const Vec3& b) {
    return std::atan2(vtvl::core::norm(vtvl::core::cross(a, b)), vtvl::core::dot(a, b));
}

recovery::Booster booster() {
    recovery::Booster b;
    b.dry = 135031.770695;
    b.isp_sl = 311.0;
    b.isp_vac = 340.0;
    b.liftoff_rated_thrust = 4.25e7;
    b.landing_fraction = 2.0 / 9.0;
    b.throttle_min = 0.30;
    return b;
}

recovery6::LandingPlan two_nodes(const Vec3& F) {
    recovery6::LandingPlan p;
    p.t = {0.0, 1.0};
    p.r = {{7.0e6, 0.0, 0.0}, {7.0e6, 0.0, 0.0}};
    p.v = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    p.F = {F, F};
    p.m = {1.5e5, 1.5e5};
    return p;
}

TEST(DC3aTracking, OnThePlanTheCommandIsTheFeedForward) {
    const auto p = two_nodes({3.0e6, 0.0, 0.0});
    const auto c = recovery6::track(p, 0.5, 0.5, p.r[0], p.v[0], {1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0);
    EXPECT_NEAR(c.accel, 20.0, 1e-12);
    EXPECT_NEAR(ang(c.u, {1.0, 0.0, 0.0}), 0.0, 1e-12);
    EXPECT_NEAR(c.position_error, 0.0, 0.0);
    EXPECT_FALSE(c.cone_limited);
    // A position error adds wp^2 x error to the command (wp 0.5: 0.25 per metre).
    const auto d = recovery6::track(p, 0.5, 0.5, p.r[0] - Vec3{4.0, 0.0, 0.0}, p.v[0], {1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0);
    EXPECT_NEAR(d.accel, 21.0, 1e-9);
}

TEST(DC3aTracking, TheConeAndTheTurnRateLimitTheDirection) {
    const Vec3 up{1.0, 0.0, 0.0};
    const auto p = two_nodes({1.0e6, 1.0e6, 0.0});   // 45 deg from up
    const auto c = recovery6::track(p, 0.0, 0.0, p.r[0], p.v[0], up, up, 1.0);
    EXPECT_TRUE(c.cone_limited);
    EXPECT_NEAR(ang(c.u, up), 30.0 * kDeg, 1e-12);
    const auto d = recovery6::track(p, 0.0, 0.0, p.r[0], p.v[0], up, up, 0.2 * kDeg);
    EXPECT_NEAR(ang(d.u, up), 0.2 * kDeg, 1e-12);
}

TEST(DC3aTracking, InvalidPlansAreRefused) {
    int refused = 0;
    auto p = two_nodes({1.0e6, 0.0, 0.0});
    p.t = {1.0, 1.0};
    try { p.validate(); } catch (const std::invalid_argument&) { ++refused; }
    p = two_nodes({1.0e6, 0.0, 0.0});
    p.wp = -1.0;
    try { p.validate(); } catch (const std::invalid_argument&) { ++refused; }
    p = two_nodes({1.0e6, 0.0, 0.0});
    p.m = {1.0};
    try { p.validate(); } catch (const std::invalid_argument&) { ++refused; }
    EXPECT_NEAR(refused, 3, 0);
    p = two_nodes({1.0e6, 0.0, 0.0});
    p.validate();
}

// S2-06 (d): a plan made by flying a fixed command in Ideal mode; flown back with zero gains from its own start it
// is reproduced; from a start 20 m and 2 m/s off, the gains bring the end much closer than no gains do.
TEST(DC3aTracking, IdealFlightReproducesThePlanAndTheGainsCorrectAnOffset) {
    const auto b = booster();
    recovery6::Body body;
    body.ca = {{0.0}, {b.cd}};
    const recovery::Environment env;
    const double h = 0.02;
    recovery::Site site;
    const recovery::GateTolerance tol;
    const auto fr = recovery::make_frames(site);   // at t = 0 ECI and ECEF coincide
    const Vec3 r0 = fr.gate + fr.tu * 3000.0;
    const Vec3 u = fr.tu * std::cos(10.0 * kDeg) + fr.te * std::sin(10.0 * kDeg);
    const Vec3 v0 = fr.tu * -150.0 + vtvl::core::cross(Vec3{0.0, 0.0, 7.2921159e-5}, r0);
    const recovery::Y y0{r0.x, r0.y, r0.z, v0.x, v0.y, v0.z, b.dry + 15000.0, 0.0};
    recovery6::X x = recovery6::from_3dof(y0, u);
    recovery6::LandingPlan plan;
    const recovery6::Command cmd{u, b.landing_fraction, 25.0};
    for (int k = 0; k <= 400; ++k) {   // 8 s, a node every 0.2 s
        if (k % 10 == 0) {
            plan.t.push_back(k * h);
            plan.r.push_back({x[0], x[1], x[2]});
            plan.v.push_back({x[3], x[4], x[5]});
            plan.m.push_back(x[13]);
            plan.F.push_back(u * (25.0 * x[13]));
        }
        if (k < 400) x = recovery6::rk4(b, body, env, cmd, recovery6::Mode::Ideal, x, h);
    }
    plan.wp = 0.0;
    plan.zeta = 0.0;
    const auto same = recovery6::fly_plan_ideal(b, body, env, site, tol, plan, y0, h);
    const Vec3 end{plan.r.back()};
    const auto dist = [&](const recovery6::PlanFlight& f) { return vtvl::core::norm(Vec3{f.x_end[0], f.x_end[1], f.x_end[2]} - end); };
    EXPECT_LT(dist(same), 0.05);
    recovery::Y off = y0;
    off[1] += 20.0;
    off[4] += 2.0;
    const auto open = recovery6::fly_plan_ideal(b, body, env, site, tol, plan, off, h);
    plan.wp = 0.5;
    plan.zeta = 0.8;
    const auto closed = recovery6::fly_plan_ideal(b, body, env, site, tol, plan, off, h);
    EXPECT_GT(dist(open), 30.0);
    EXPECT_LT(dist(closed), 0.25 * dist(open));
}

}  // namespace

namespace {

// DC-3a stage 2c, S2c-06 (b): no steering without a miss, and the tilt is bounded by the cap.
TEST(DC3aEntryAim, NoMissNoTiltAndTheCapHolds) {
    using vtvl::orbit::recovery6::EntryAim;
    const EntryAim a;
    const double J[2][2] = {{100.0, 0.0}, {0.0, 100.0}};   // 100 m per m/s
    const Vec3 retro{0.0, 0.0, 1.0}, d{1.0, 0.0, 0.0}, c{0.0, 1.0, 0.0};
    const auto z = vtvl::orbit::recovery6::entry_aim_command(a, 0.0, 0.0, J, retro, d, c, 30.0);
    EXPECT_NEAR(z.tilt_deg, 0.0, 0.0);
    EXPECT_NEAR(ang(z.u, retro), 0.0, 1e-15);
    // 300 m east: dv = -3 m/s along d, a_side = 1 m/s^2: tilt atan(1/30) = 1.909 deg, toward -d.
    const auto s = vtvl::orbit::recovery6::entry_aim_command(a, 300.0, 0.0, J, retro, d, c, 30.0);
    EXPECT_NEAR(s.tilt_deg, std::atan(1.0 / 30.0) / kDeg, 1e-12);
    EXPECT_LT(s.u.x, 0.0);
    const auto big = vtvl::orbit::recovery6::entry_aim_command(a, 1.0e5, 0.0, J, retro, d, c, 30.0);
    EXPECT_NEAR(big.tilt_deg, 3.0, 1e-12);
    EXPECT_NEAR(ang(big.u, retro), 3.0 * kDeg, 1e-12);
}

}  // namespace
