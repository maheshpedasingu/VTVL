// Phase 7b: landing guidance (model M-16; decisions P7-05 to P7-08).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <string>
#include <vector>

#include "core/frames.hpp"
#include "core/quaternion.hpp"
#include "fsw/attitude_control.hpp"
#include "fsw/guidance.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"

using vtvl::core::Vec3;
using vtvl::interfaces::FlightPhase;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

double event_time(const vtvl::sim::RunResult& r, const std::string& prefix) {
    for (const auto& e : r.events) {
        if (e.name.rfind(prefix, 0) == 0) {
            return e.t_s;
        }
    }
    return -1.0;
}

// A guidance object already in its landing burn (driven there with synthetic input).
vtvl::fsw::GuidanceInput falling(double t, double z, double vz) {
    vtvl::fsw::GuidanceInput in;
    in.t_s = t;
    in.valid = true;
    in.r_L = {0.0, 0.0, z};
    in.v_L = {0.0, 0.0, vz};
    in.q_LB = vtvl::fsw::fsw_upright_attitude();
    in.usable_propellant_kg = 1300.0;
    return in;
}

vtvl::fsw::HopGuidance in_descent(const vtvl::fsw::GuidanceConfig& cfg) {
    vtvl::fsw::HopGuidance g(cfg);
    (void)g.step(falling(1.0, 4.4, 0.0));       // -> Ignition
    (void)g.step(falling(1.01, 4.5, 1.0));      // -> VerticalRise
    auto in = falling(2.0, 600.0, 40.0);
    in.usable_propellant_kg = 100.0;            // the reserve guard cuts off -> Coast
    (void)g.step(in);
    (void)g.step(falling(3.0, 650.0, -0.1));    // -> Descent
    return g;
}

}  // namespace

// The whole mission on the ideal sensor: every phase in order, landed within limits.
TEST(Phase7Landing, GuidedLandingFlysEveryPhaseAndLandsWithinLimits) {
    const auto sc = scenario("guided_landing_ideal.toml");
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    std::vector<std::string> transitions;
    for (const auto& e : res.events) {
        if (e.name.rfind("guidance ", 0) == 0) {
            transitions.push_back(e.name.substr(9, e.name.find(':') - 9));
        }
    }
    const std::vector<std::string> expected{
        "PadHold -> Ignition",      "Ignition -> VerticalRise",       "VerticalRise -> PitchOver",
        "PitchOver -> Coast",       "Coast -> Descent",               "Descent -> LandingBurn",
        "LandingBurn -> TerminalDescent", "TerminalDescent -> Landed"};
    ASSERT_EQ(transitions.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_TRUE(transitions[i] == expected[i]);
    }
    EXPECT_TRUE(res.termination == "landed");
    EXPECT_TRUE(res.rejected_commands == 0);
    const auto& td = res.touchdown;
    EXPECT_TRUE(td.within_limits);
    EXPECT_LT(td.miss_distance_m(), 2.0);
    EXPECT_LT(td.vertical_speed_m_s, 1.0);
    // Order: feet touch, switches close (after their delay), then the cutoff.
    const double t_touch = event_time(res, "touchdown");
    const double t_switch = event_time(res, "leg_switch_closed");
    const double t_landed = event_time(res, "guidance TerminalDescent -> Landed");
    EXPECT_GT(t_switch, t_touch);
    EXPECT_GE(t_landed, t_switch + sc.vehicle.leg_switch_delay_s - 1e-9);
    EXPECT_LT(t_landed, t_switch + sc.vehicle.leg_switch_delay_s + 0.0101);  // next 10 ms cycle
    EXPECT_GE(event_time(res, "cutoff_command"), 0.0);
}

// P7-05: in a contact run the vehicle stands on its legs, compressed by its weight;
// with no thrust it stays there (no liftoff, no touchdown).
TEST(Phase7Landing, VehicleStandsOnItsLegsBeforeLaunch) {
    auto sc = scenario("guided_landing_ideal.toml");
    const double static_d = sc.initial.m_kg * sc.gravity.g0_m_s2 / (4.0 * sc.vehicle.legs.stiffness_n_m);
    const double x_cm =
        vtvl::world::mass_properties(sc.vehicle.mass_model, sc.initial.m_kg - sc.vehicle.dry_mass_kg).x_cm_m;
    EXPECT_NEAR(vtvl::world::lowest_foot_z(sc.vehicle.legs, sc.initial.r_L, sc.initial.q_LB, x_cm), -static_d, 1e-12);
    sc.guidance.throttle = 0.4;  // cannot lift off: guidance aborts after 4 s
    sc.max_time_s = 8.0;
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_LT(event_time(res, "liftoff"), 0.0);
    EXPECT_FALSE(res.touchdown.occurred);
    EXPECT_LT(vtvl::core::norm(res.final_state.v_L), 1e-3);
    // Within 2 cm: the 4 s burn at 40 % (thrust below weight) made it lighter, so the
    // legs compress less and the CoM moved up within the vehicle.
    EXPECT_NEAR(res.final_state.r_L.z, sc.initial.r_L.z, 0.02);
}

TEST(Phase7Landing, DesignDecelerationFromTheEngineModel) {
    const auto cfg = scenario("guided_landing_ideal.toml").guidance;
    const vtvl::fsw::HopGuidance g(cfg);
    const auto& m = cfg.model;
    const double thrust = cfg.landing.design_throttle * m.mass_flow_max_kg_s * m.isp_vacuum_s * 9.80665 -
                          101325.0 * m.nozzle_exit_area_m2;
    EXPECT_NEAR(g.design_deceleration(2800.0), thrust / 2800.0 - m.gravity_m_s2, 1e-6);
    // Lead: 0.5 s ignition delay + 0.75 / (0.5 /s) of throttle ramp.
    EXPECT_NEAR(g.start_lead_time(), 0.5 + 0.75 / 0.5, 1e-12);
}

TEST(Phase7Landing, IgnitionWhenTheRequiredDecelerationReachesTheDesignValue) {
    const auto cfg = scenario("guided_landing_ideal.toml").guidance;
    // Falling at 40 m/s: find the foot height h* where the guard switches, from the
    // same formula, then check one metre either side.
    const vtvl::fsw::HopGuidance probe(cfg);
    const double a_d = probe.design_deceleration(cfg.table.at(1300.0).mass_kg);
    const double tl = probe.start_lead_time();
    const double g0 = cfg.model.gravity_m_s2;
    const double vz = -40.0;
    const double v1 = vz - g0 * tl;
    const double hf = cfg.landing.terminal_height_m;
    const double vf = cfg.landing.terminal_speed_m_s;
    // a_req = (v1^2 - vf^2) / (2 (h + vz tl - g tl^2 / 2 - hf)) = a_d  ->  h*
    const double h_star = (v1 * v1 - vf * vf) / (2.0 * a_d) - vz * tl + 0.5 * g0 * tl * tl + hf;
    const double h_to_z = cfg.table.at(1300.0).x_cm_m - cfg.landing.foot_x_m;
    auto above = in_descent(cfg);
    EXPECT_TRUE(above.step(falling(4.0, h_star + 1.0 + h_to_z, vz)).phase == FlightPhase::Descent);
    auto below = in_descent(cfg);
    const auto out = below.step(falling(4.0, h_star - 1.0 + h_to_z, vz));
    EXPECT_TRUE(out.phase == FlightPhase::LandingBurn);
    ASSERT_EQ(out.events.size(), std::size_t{1});
    EXPECT_GE(out.throttle, cfg.landing.throttle_min);
}

// The reference attitude points body x along the commanded thrust, tilts toward the
// site, stays within the tilt limit, and turns no faster than the slew limit.
TEST(Phase7Landing, ThrustDirectionTiltLimitAndSlew) {
    const auto cfg = scenario("guided_landing_ideal.toml").guidance;
    auto g = in_descent(cfg);
    auto in = falling(4.0, 150.0, -40.0);
    in.r_L.x = 60.0;  // 60 m east of the site: steer west
    auto out = g.step(in);
    ASSERT_TRUE(out.phase == FlightPhase::LandingBurn);
    // Clamp: rounding can put z a hair above 1 (MSVC gave 1 + 2e-16), and acos(>1) is NaN.
    double last_tilt = std::acos(std::clamp(vtvl::core::rotate(out.q_LB_ref, vtvl::core::kXHat).z, -1.0, 1.0));
    EXPECT_NEAR(last_tilt, 0.0, 1e-7);  // the burn starts upright and slews from there
    for (int k = 1; k <= 300; ++k) {
        in.t_s = 4.0 + 0.01 * k;
        out = g.step(in);
        const Vec3 xb = vtvl::core::rotate(out.q_LB_ref, vtvl::core::kXHat);
        const Vec3 f{out.accel_cmd_L.x, out.accel_cmd_L.y, out.accel_cmd_L.z + cfg.model.gravity_m_s2};
        const Vec3 fhat = vtvl::core::normalized(f);
        EXPECT_NEAR(vtvl::core::dot(xb, fhat), 1.0, 1e-12);
        const double tilt = std::acos(std::clamp(xb.z, -1.0, 1.0));
        EXPECT_LE(tilt, cfg.landing.max_tilt_rad + 1e-12);
        EXPECT_LE(std::abs(tilt - last_tilt), cfg.landing.tilt_slew_rad_s * 0.01 + 1e-9);
        EXPECT_LT(xb.x, 1e-12);  // leaning west (toward the site) or upright
        last_tilt = tilt;
        EXPECT_GE(out.throttle, cfg.landing.throttle_min);
        EXPECT_LE(out.throttle, cfg.landing.throttle_max);
    }
    EXPECT_NEAR(last_tilt, cfg.landing.max_tilt_rad, 1e-9);  // saturated after the slew
}

// P7-07: a large attitude error commands no faster rotation than the actuator can
// stop: |w_c| = sqrt(2 beta alpha_max |e|), so alpha = Kd |w_c| from rest.
TEST(Phase7Landing, LargeAttitudeErrorIsRateLimitedToWhatCanBeStopped) {
    const auto cfg = scenario("guided_landing_ideal.toml").vehicle.control;
    vtvl::fsw::AttitudeController ctl(cfg);
    vtvl::fsw::AttitudeSetpoint sp;
    sp.engaged = true;
    sp.throttle = 0.6;
    sp.thrust_expected = true;
    sp.q_LB_ref = vtvl::fsw::fsw_upright_attitude();
    vtvl::fsw::AttitudeEstimate est;
    const double e = 40.0 * kDeg;
    est.q_LB = sp.q_LB_ref * vtvl::core::from_axis_angle(Vec3{0, 1, 0}, e);
    est.usable_propellant_kg = 1300.0;
    est.specific_force_x_m_s2 = 12.0;
    (void)ctl.step(sp, est);
    const auto& tel = ctl.telemetry();
    const auto vp = cfg.table.at(1300.0);
    const double thrust = tel.thrust_estimate_n;
    const double a_max = thrust * vp.x_cm_m * std::sin(cfg.gimbal_limit_rad) / vp.j_transverse_kg_m2;
    const double kd = 2.0 * cfg.pitch_yaw_damping * cfg.pitch_yaw_natural_freq_rad_s;
    EXPECT_NEAR(tel.alpha_cmd_B.y, -kd * std::sqrt(2.0 * cfg.braking_fraction * a_max * e), 1e-9);
    // A small error is untouched: the linear law of Phase 6b.
    vtvl::fsw::AttitudeController lin(cfg);
    est.q_LB = sp.q_LB_ref * vtvl::core::from_axis_angle(Vec3{0, 1, 0}, 0.5 * kDeg);
    (void)lin.step(sp, est);
    const double kp = cfg.pitch_yaw_natural_freq_rad_s * cfg.pitch_yaw_natural_freq_rad_s;
    EXPECT_NEAR(lin.telemetry().alpha_cmd_B.y, -kp * 0.5 * kDeg, 1e-12);
}

TEST(Phase7Landing, LandingScenariosLoadAndRequireContact) {
    const auto sc = scenario("guided_landing.toml");
    EXPECT_TRUE(sc.guidance.landing.enabled);
    EXPECT_TRUE(sc.landing_contact);
    EXPECT_NEAR(sc.guidance.landing.foot_x_m, sc.vehicle.legs.foot_x_m, 0.0);
    EXPECT_NEAR(sc.guidance.landing.ignition_delay_s, sc.vehicle.engine.ignition_delay_s, 0.0);
}
