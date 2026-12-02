// DC-6d (owner's answer "Add propellant to the capture", 2026-12-02): mass flow in DC-1's capture. Off by default
// (isp 0): DC-1's results are unchanged. The end-to-end chain is tested in python/tests/test_dc6d.py.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "tower/capture.hpp"
#include "tower/tower.hpp"

namespace {

using namespace vtvl::tower;
constexpr double kPi = 3.14159265358979323846;

struct CatchCase {
    Tower tw;
    Interface v;
    Approach ap;
    Sensing se;
    ArmLogic arms;
    S s{};
    CatchCase() {
        v.hardpoints[1].azimuth_deg = 180.0;
        v.mass_kg = 1.0e5;
        s[QW] = std::cos(-0.25 * kPi);
        s[QW + 2] = std::sin(-0.25 * kPi);   // body +x up
        s[RX] = tw.catch_x_m;
        s[RX + 2] = seat_height(tw, v) + 100.0 - (v.hardpoints[0].station_m - v.x_cg_m);
        s[TH0] = s[TH1] = arms.open_deg * kPi / 180.0;
    }
    CaptureRun fly(double duration = 3.0) const { return fly_capture(tw, v, ap, se, arms, CaptureLimits{}, s, duration, 1e-3); }
};

}  // namespace

TEST(DC6Catch, MassFlowOffLeavesTheCaptureUnchanged) {
    CatchCase a;
    CatchCase b;
    b.ap.isp_s = 0.0;
    b.ap.propellant_kg = 1.0;   // ignored without flow
    const CaptureRun ra = a.fly(), rb = b.fly();
    for (std::size_t i = 0; i < ra.state_end.size(); ++i) EXPECT_NEAR(ra.state_end[i], rb.state_end[i], 0.0);
    EXPECT_NEAR(rb.propellant_used_kg, 0.0, 0.0);
    EXPECT_NEAR(rb.mass_end_kg, a.v.mass_kg, 0.0);
    EXPECT_TRUE(rb.flameout_s < 0.0);
}

TEST(DC6Catch, PropellantFollowsTheThrustHistory) {
    CatchCase c;
    c.ap.isp_s = 330.0;
    c.ap.propellant_kg = 50000.0;
    const CaptureRun r = c.fly(3.0);
    // The trace holds the thrust every 0.05 s; the mass flow integrates it at every 1 ms step.
    double impulse = 0.0;
    for (std::size_t k = 1; k < r.trace.size(); ++k) impulse += 0.5 * (r.trace[k][23] + r.trace[k - 1][23]) * (r.trace[k][0] - r.trace[k - 1][0]);
    const double expect = impulse / (9.80665 * 330.0);
    EXPECT_NEAR(r.propellant_used_kg, expect, 0.01 * expect);
    EXPECT_NEAR(r.mass_end_kg, c.v.mass_kg - r.propellant_used_kg, 1e-6);
    EXPECT_TRUE(r.flameout_s < 0.0);
}

TEST(DC6Catch, RunningOutIsAFailureNotACapture) {
    CatchCase c;
    c.ap.isp_s = 330.0;
    c.ap.propellant_kg = 200.0;   // about half a second at hover
    const CaptureRun r = c.fly(20.0);
    EXPECT_TRUE(r.flameout_s > 0.0 && r.flameout_s < 2.0);
    EXPECT_NEAR(r.propellant_used_kg, 200.0, 1e-9);
    EXPECT_TRUE(r.outcome == "capture_failed" || r.outcome == "tower_strike");
    bool named = false;
    for (const auto& w : r.cap.reasons) named = named || w.find("flame-out") != std::string::npos;
    EXPECT_TRUE(named);
}

TEST(DC6Catch, InvalidPropellantIsRefused) {
    CatchCase c;
    c.ap.isp_s = -1.0;
    bool threw = false;
    try {
        (void)c.fly(0.1);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}
