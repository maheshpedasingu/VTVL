// DC-1 increments 1 and 2 (docs/specs/DC1_TOWER_CAPTURE.md): tower geometry and contact, capture guidance,
// C++ unit level.
// The dynamics are tested against closed forms and the Python reference in python/tests/test_tower.py.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "tower/capture.hpp"
#include "tower/sequence.hpp"
#include "tower/tower.hpp"

namespace {

using namespace vtvl::tower;

TEST(DC1Tower, ClosestPointsOfSegments) {
    double s = 0.0, t = 0.0;
    closest_points({{0, 0, 0}, {10, 0, 0}}, {{5, -1, 2}, {5, 1, 2}}, s, t);   // crossing, 2 m apart
    EXPECT_NEAR(s, 0.5, 1e-15);
    EXPECT_NEAR(t, 0.5, 1e-15);
    closest_points({{0, 0, 0}, {1, 0, 0}}, {{3, 1, 0}, {4, 1, 0}}, s, t);     // collinear-ish, end to end
    EXPECT_NEAR(s, 1.0, 1e-15);
    EXPECT_NEAR(t, 0.0, 1e-15);
}

TEST(DC1Tower, GapAngleCentresEachArmBetweenBodyAndPinTip) {
    Tower tw;
    Interface v;
    const double th = gap_angle(tw, 0, v, 0.1);
    const Segment a = arm_segment(tw, 0, th, 0.0);
    const double f = (tw.catch_x_m - a.a.x) / (a.b.x - a.a.x);
    EXPECT_NEAR(a.a.y + f * (a.b.y - a.a.y), 0.5 * v.diameter_m + 0.1 + tw.arms[0].radius, 1e-12);
    const Segment b = arm_segment(tw, 1, gap_angle(tw, 1, v, 0.1), 0.0);
    EXPECT_NEAR(b.a.y + f * (b.b.y - b.a.y), -(0.5 * v.diameter_m + 0.1 + tw.arms[1].radius), 1e-12);   // mirrored
}

TEST(DC1Tower, SymmetricSeatLoadsBothArmsEquallyWithNoMoment) {
    Tower tw;
    Interface v;
    v.hardpoints[1].azimuth_deg = 180.0;
    S s{};
    const double c = std::cos(-0.25 * 3.14159265358979323846), sn = std::sin(-0.25 * 3.14159265358979323846);
    s[QW] = c;
    s[QW + 2] = sn;   // body +x up
    s[RX] = tw.catch_x_m;
    s[RX + 2] = tw.carriage_height_m + tw.arms[0].radius + v.hardpoints[0].radius_m - (v.hardpoints[0].station_m - v.x_cg_m) - 0.002;
    s[TH0] = gap_angle(tw, 0, v, 0.1);
    s[TH1] = gap_angle(tw, 1, v, 0.1);
    const Loads L = loads(tw, v, s, {0.0, 0.0});
    EXPECT_NEAR(L.arm_force_z[0], L.arm_force_z[1], 1e-6 * std::abs(L.arm_force_z[0]));
    EXPECT_LT(L.arm_force_z[0], 0.0);   // the vehicle pushes each arm down
    EXPECT_NEAR(L.force_T.z, -(L.arm_force_z[0] + L.arm_force_z[1]), 1e-6);
    EXPECT_NEAR(L.force_T.y, 0.0, 1e-6);
    EXPECT_NEAR(L.moment_B.x, 0.0, 1e-3);
    EXPECT_FALSE(L.strike);
}

TEST(DC1Tower, InvalidValuesAreRefused) {
    Tower tw;
    tw.arms[1].stroke_m = 0.0;
    bool threw = false;
    try {
        tw.validate();
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}

TEST(DC1Capture, ReferencePointIsTheHardpointMidpointAndSeatHeightTheArmTop) {
    Tower tw;
    Interface v;
    v.hardpoints[1].azimuth_deg = 180.0;
    S s{};
    const double c = std::cos(-0.25 * 3.14159265358979323846), sn = std::sin(-0.25 * 3.14159265358979323846);
    s[QW] = c;
    s[QW + 2] = sn;   // body +x up
    s[RX] = 3.0;
    s[RX + 1] = -1.0;
    s[RX + 2] = 50.0;
    const Vec3 r = reference_point(v, s);
    EXPECT_NEAR(r.x, 3.0, 1e-9);
    EXPECT_NEAR(r.y, -1.0, 1e-9);
    EXPECT_NEAR(r.z, 50.0 + v.hardpoints[0].station_m - v.x_cg_m, 1e-9);
    EXPECT_NEAR(seat_height(tw, v), tw.carriage_height_m + tw.arms[0].radius + v.hardpoints[0].radius_m, 1e-12);
}

TEST(DC1Capture, FlightIsDeterministicAndHoverMarginIsWeightOverMinimumThrust) {
    Tower tw;
    Interface v;
    v.hardpoints[1].azimuth_deg = 180.0;
    v.mass_kg = 1.0e5;
    Approach ap;
    Sensing se;
    ArmLogic arms;
    S s{};
    const double c = std::cos(-0.25 * 3.14159265358979323846), sn = std::sin(-0.25 * 3.14159265358979323846);
    s[QW] = c;
    s[QW + 2] = sn;
    s[RX] = tw.catch_x_m;
    s[RX + 2] = seat_height(tw, v) + 100.0 - (v.hardpoints[0].station_m - v.x_cg_m);
    s[TH0] = s[TH1] = arms.open_deg * 3.14159265358979323846 / 180.0;
    const CaptureRun a = fly_capture(tw, v, ap, se, arms, CaptureLimits{}, s, 2.0, 1e-3);
    const CaptureRun b = fly_capture(tw, v, ap, se, arms, CaptureLimits{}, s, 2.0, 1e-3);
    for (std::size_t i = 0; i < a.state_end.size(); ++i) EXPECT_NEAR(a.state_end[i], b.state_end[i], 0.0);
    EXPECT_NEAR(a.hover_margin, v.mass_kg * tw.gravity / (ap.throttle_min * ap.max_thrust_n), 1e-12);
    EXPECT_GT(a.trace.size(), 30u);
}

TEST(DC1Sequence, InvalidValuesAreRefusedAndAFailedFirstCatchRefusesTheSecond) {
    Tower tw;
    VehicleCase c;
    c.v.hardpoints[1].azimuth_deg = 180.0;
    c.duration_s = 1.0;   // far above the tower: no contact in 1 s, so the first catch is not "captured"
    const double cq = std::cos(-0.25 * 3.14159265358979323846), sq = std::sin(-0.25 * 3.14159265358979323846);
    c.gate[QW] = cq;
    c.gate[QW + 2] = sq;
    c.gate[RX] = tw.catch_x_m;
    c.gate[RX + 2] = 300.0;
    SequenceValues q;
    q.lower_rate_m_s = 0.0;
    bool threw = false;
    try {
        (void)run_sequence(tw, c, c, q, 1e-3);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
    q.lower_rate_m_s = 1.0;
    const SequenceRun R = run_sequence(tw, c, c, q, 1e-3);
    EXPECT_FALSE(R.second_flown);
    EXPECT_TRUE(R.second_outcome == "refused");
    EXPECT_TRUE(R.events.back().state == "not_ready");
}

}  // namespace
