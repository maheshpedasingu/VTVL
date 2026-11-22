// Phase 8a: wind, turbulence, gust, cross-flow drag, and flying with the engine
// kept lit (models M-17, M-6, M-16; decisions P8-01 to P8-03).
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <numbers>
#include <string>
#include <vector>

#include "core/quaternion.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "world/aero.hpp"
#include "world/atmosphere.hpp"
#include "world/rigid_body.hpp"
#include "world/wind.hpp"

using vtvl::core::Vec3;

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

vtvl::world::WindParams steady(double speed, double dir_rad) {
    vtvl::world::WindParams p;
    p.enabled = true;
    p.reference_speed_m_s = speed;
    p.reference_height_m = 10.0;
    p.shear_exponent = 1.0 / 7.0;
    p.min_height_m = 1.0;
    p.direction_rad = dir_rad;
    return p;
}

}  // namespace

TEST(Phase8Wind, PowerLawProfileAndDirection) {
    const auto p = steady(6.0, std::numbers::pi / 2.0);  // toward +y
    const Vec3 w10 = vtvl::world::mean_wind_L(p, 10.0);
    EXPECT_NEAR(w10.x, 0.0, 1e-15);
    EXPECT_NEAR(w10.y, 6.0, 1e-12);
    EXPECT_NEAR(vtvl::world::mean_wind_L(p, 160.0).y, 6.0 * std::pow(16.0, 1.0 / 7.0), 1e-12);
    // Below the minimum height the 1 m value is used (no singularity at the ground).
    EXPECT_NEAR(vtvl::world::mean_wind_L(p, 0.0).y, vtvl::world::mean_wind_L(p, 1.0).y, 0.0);
    EXPECT_NEAR(vtvl::world::mean_wind_L(p, -3.0).y, vtvl::world::mean_wind_L(p, 1.0).y, 0.0);
    vtvl::world::WindParams off;
    EXPECT_NEAR(vtvl::core::norm(vtvl::world::mean_wind_L(off, 50.0)), 0.0, 0.0);
}

TEST(Phase8Wind, OneMinusCosineGust) {
    auto p = steady(0.0, 0.0);
    p.gust_amplitude_m_s = 4.0;
    p.gust_start_s = 10.0;
    p.gust_duration_s = 2.0;
    p.gust_direction_rad = 0.0;
    EXPECT_NEAR(vtvl::world::gust_L(p, 9.999).x, 0.0, 0.0);
    EXPECT_NEAR(vtvl::world::gust_L(p, 10.5).x, 2.0, 1e-12);  // a quarter in: half the amplitude
    EXPECT_NEAR(vtvl::world::gust_L(p, 11.0).x, 4.0, 1e-12);  // midway: the peak
    EXPECT_NEAR(vtvl::world::gust_L(p, 12.001).x, 0.0, 0.0);
}

// The Gauss-Markov turbulence: standard deviation sigma and correlation exp(-lag/tau).
TEST(Phase8Wind, TurbulenceStatistics) {
    auto p = steady(0.0, 0.0);
    p.turbulence_sigma_horizontal_m_s = 1.5;
    p.turbulence_sigma_vertical_m_s = 0.5;
    p.turbulence_time_s = 2.0;
    vtvl::world::Turbulence turb(p, 7);
    const double h = 0.01;
    const int n = 2'000'000;  // 20 000 s, 10 000 correlation times
    const int lag = 200;      // 2 s = tau
    std::vector<double> x(static_cast<std::size_t>(n));
    double s2x = 0.0, s2z = 0.0, mean = 0.0;
    for (int k = 0; k < n; ++k) {
        x[static_cast<std::size_t>(k)] = turb.value().x;
        mean += turb.value().x;
        s2x += turb.value().x * turb.value().x;
        s2z += turb.value().z * turb.value().z;
        turb.step(h);
    }
    mean /= n;
    const double sx = std::sqrt(s2x / n);
    const double sz = std::sqrt(s2z / n);
    double c = 0.0;
    for (int k = 0; k + lag < n; ++k) {
        c += x[static_cast<std::size_t>(k)] * x[static_cast<std::size_t>(k + lag)];
    }
    c /= (n - lag) * sx * sx;
    // Sampling errors for a correlated process over T = 20 000 s: the mean has a
    // standard deviation of sigma sqrt(2 tau / T) = 0.021 m/s (tolerance about 4 of
    // them); sigma and the correlation are good to 1-2 %.
    EXPECT_NEAR(mean, 0.0, 0.085);
    EXPECT_NEAR(sx, 1.5, 0.05);
    EXPECT_NEAR(sz, 0.5, 0.02);
    EXPECT_NEAR(c, std::exp(-1.0), 0.03);
    // Reproducible from its seed.
    vtvl::world::Turbulence a(p, 7), b(p, 7);
    for (int k = 0; k < 100; ++k) {
        a.step(h);
        b.step(h);
    }
    EXPECT_NEAR(a.value().y, b.value().y, 0.0);
}

// Cross-flow drag (M-6): side-on, F = 1/2 rho V^2 (S C_Na + C_dc A_p); at a small
// angle the linear normal force dominates.
TEST(Phase8Wind, CrossFlowDrag) {
    const auto sc = scenario("guided_landing_wind.toml");
    const auto& a = sc.vehicle.aero;
    vtvl::world::AtmosphereState atm;
    atm.density_kg_m3 = 1.2;
    atm.speed_of_sound_m_s = 340.0;
    const double v = 8.0;
    const auto side = vtvl::world::aero_force(a, atm, Vec3{0.0, v, 0.0});
    const double q = 0.5 * 1.2 * v * v;
    EXPECT_NEAR(side.force_B.y, -q * (a.reference_area_m2 * a.normal_force_slope_per_rad +
                                      a.crossflow_drag_coefficient * a.planform_area_m2),
                1e-9);
    EXPECT_NEAR(a.planform_area_m2, 2.0 * 0.6 * 10.0, 1e-12);
    const double alpha = 0.01;
    const auto small = vtvl::world::aero_force(a, atm, Vec3{v * std::cos(alpha), v * std::sin(alpha), 0.0});
    const double linear = q * a.reference_area_m2 * a.normal_force_slope_per_rad * std::sin(alpha);
    EXPECT_NEAR(-small.force_B.y / linear, 1.0, 0.05);  // cross-flow adds under 5 % at 0.6 deg
}

// The aerodynamic force comes from the air-relative velocity: an upright vehicle at
// rest in a wind is pushed downwind; one drifting with the wind feels nothing.
TEST(Phase8Wind, AeroUsesTheAirRelativeVelocity) {
    const auto sc = scenario("guided_landing_wind.toml");
    vtvl::world::DynamicsContext ctx;
    ctx.gravity = &sc.gravity;
    ctx.atmosphere = &sc.atmosphere;
    ctx.aero = &sc.vehicle.aero;
    ctx.rcs = &sc.vehicle.rcs;
    ctx.mass_model = &sc.vehicle.mass_model;
    ctx.dry_mass_kg = sc.vehicle.dry_mass_kg;
    ctx.engine = &sc.vehicle.engine;
    const auto wind = steady(6.0, std::numbers::pi / 2.0);
    ctx.wind = &wind;
    vtvl::world::VehicleState y = sc.initial;
    y.r_L = {0.0, 0.0, 100.0};
    const auto still = vtvl::world::evaluate_forces(y, ctx);
    const Vec3 f_L = vtvl::core::rotate(y.q_LB, still.force_B);
    EXPECT_GT(f_L.y, 100.0);  // pushed toward +y, downwind
    EXPECT_NEAR(f_L.x, 0.0, 1e-9);
    y.v_L = vtvl::world::mean_wind_L(wind, 100.0);
    const auto drifting = vtvl::world::evaluate_forces(y, ctx);
    EXPECT_NEAR(vtvl::core::norm(drifting.force_B), 0.0, 1e-9);
    EXPECT_NEAR(drifting.wind_L.y, y.v_L.y, 0.0);
}

TEST(Phase8Wind, ScenariosWithoutAWindSectionHaveStillAir) {
    EXPECT_FALSE(scenario("guided_landing.toml").wind.enabled);
    const auto w = scenario("guided_landing_wind.toml");
    EXPECT_TRUE(w.wind.enabled);
    EXPECT_TRUE(w.guidance.keep_engine_lit);
}

// P8-02 on the ideal sensor in still air: the engine never shuts down in flight, the
// apogee predictor (minimum thrust kept) still lands within 2 % of the target, and the
// vehicle lands within limits.
TEST(Phase8Wind, KeepingTheEngineLitStillHitsTheApogeeAndLands) {
    auto sc = scenario("guided_landing_wind.toml");
    sc.wind = vtvl::world::WindParams{};
    sc.sensor_mode = vtvl::sim::SensorMode::Ideal;
    sc.truth_access = true;
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_NEAR(res.apogee_m, sc.guidance.target_apogee_m, 0.02 * sc.guidance.target_apogee_m);
    double t_shutdown = -1.0, t_leg = -1.0;
    for (const auto& e : res.events) {
        if (e.name == "shutdown" && t_shutdown < 0.0) {
            t_shutdown = e.t_s;
        }
        if (e.name == "leg_switch_closed") {
            t_leg = e.t_s;
        }
    }
    EXPECT_GT(t_leg, 0.0);
    EXPECT_GE(t_shutdown, t_leg);  // the only shutdown is after touchdown
    EXPECT_TRUE(res.termination == "landed");
    EXPECT_TRUE(res.touchdown.within_limits);
}

// A tumbling vehicle can reach the ground nose first: that is a crash, not a landing.
TEST(Phase8Wind, NoseFirstImpactIsACrash) {
    auto sc = scenario("drop_test.toml");
    sc.initial.q_LB = vtvl::core::from_axis_angle(Vec3{0.0, 1.0, 0.0}, std::numbers::pi / 2.0);  // nose down
    sc.initial.r_L.z = 8.0;
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(res.termination == "crashed");
    EXPECT_TRUE(res.touchdown.outcome == "crashed");
    EXPECT_FALSE(res.touchdown.within_limits);
}
