// Phase 8: tests for the conditions of acceptance of P8-01 to P8-04 (docs/DECISIONS.md):
// collision geometry (C4.1), keep_engine_lit off by default (C2.1), reproducible wind
// (G1), and the turbulence stepping fix. These are SOFTWARE tests: they show the code
// does what model M-15/M-17 says, not that the model matches a real vehicle (G2).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <numbers>
#include <string>

#include "core/quaternion.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "world/landing_gear.hpp"
#include "world/mass_properties.hpp"
#include "world/wind.hpp"

using vtvl::core::Quaternion;
using vtvl::core::Vec3;

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

// Brute force: the lowest of many points on the rims and along the generators.
double sampled_structure_z(const vtvl::world::LegParams& p, const Vec3& r, const Quaternion& q, double x_cm) {
    double low = 1e300;
    for (int i = 0; i < p.structure_count; ++i) {
        const auto& c = p.structure[static_cast<std::size_t>(i)];
        for (int k = 0; k <= 50; ++k) {
            const double f = k / 50.0;
            const double x = c.x_a_m + f * (c.x_b_m - c.x_a_m);
            const double rad = c.r_a_m + f * (c.r_b_m - c.r_a_m);
            for (int j = 0; j < 3600; ++j) {
                const double a = 2.0 * std::numbers::pi * j / 3600.0;
                const Vec3 pb{x - x_cm, rad * std::cos(a), rad * std::sin(a)};
                low = std::min(low, r.z + vtvl::core::rotate(q, pb).z);
            }
        }
    }
    return low;
}

Quaternion tilted(double tilt_rad, double azimuth_rad) {
    // Upright (body x up), then tilted by tilt_rad about a horizontal axis.
    const Vec3 axis{-std::sin(azimuth_rad), std::cos(azimuth_rad), 0.0};
    return vtvl::core::from_axis_angle(axis, tilt_rad) *
           vtvl::core::from_axis_angle(Vec3{0.0, 1.0, 0.0}, -std::numbers::pi / 2.0);
}

bool has_event(const vtvl::sim::RunResult& r, const std::string& name) {
    return std::any_of(r.events.begin(), r.events.end(), [&](const auto& e) { return e.name == name; });
}

}  // namespace

// C4.1: the closed form (lowest point of a frustum is on an end rim) against sampling.
TEST(Phase8Conditions, StructureLowestPointMatchesSampling) {
    const auto p = scenario("drop_test.toml").vehicle.legs;
    ASSERT_TRUE(p.structure_count == 2);
    const Vec3 r{1.0, -2.0, 7.0};
    const double x_cm = 4.0;
    for (double tilt_deg : {0.0, 10.0, 37.0, 90.0, 120.0, 180.0}) {
        for (double az_deg : {0.0, 63.0}) {
            const Quaternion q = tilted(tilt_deg * std::numbers::pi / 180.0, az_deg * std::numbers::pi / 180.0);
            const double exact = vtvl::world::lowest_structure_z(p, r, q, x_cm);
            EXPECT_NEAR(exact, sampled_structure_z(p, r, q, x_cm), 1e-5) << tilt_deg << " deg";
            EXPECT_LE(vtvl::world::lowest_point_z(p, r, q, x_cm), exact);
        }
    }
    // Upright: the nozzle exit (x = -0.8). Horizontal: the body side (radius 0.6).
    // Nose down: the nose rim (x = 10).
    EXPECT_NEAR(vtvl::world::lowest_structure_z(p, r, tilted(0.0, 0.0), x_cm), r.z + (-0.8 - x_cm), 1e-12);
    EXPECT_NEAR(vtvl::world::lowest_structure_z(p, r, tilted(std::numbers::pi / 2.0, 0.0), x_cm), r.z - 0.6, 1e-12);
    EXPECT_NEAR(vtvl::world::lowest_structure_z(p, r, tilted(std::numbers::pi, 0.0), x_cm), r.z - (10.0 - x_cm),
                1e-12);
}

// C4.1: no collision point is farther from the CoM than the reach (used to skip the
// geometry high above the ground).
TEST(Phase8Conditions, GeometryReachBoundsEveryPoint) {
    const auto p = scenario("drop_test.toml").vehicle.legs;
    const double x_cm = 3.5;
    const double reach = vtvl::world::geometry_reach(p, x_cm);
    for (double tilt_deg = 0.0; tilt_deg <= 180.0; tilt_deg += 5.0) {
        const Quaternion q = tilted(tilt_deg * std::numbers::pi / 180.0, 0.3);
        EXPECT_GE(vtvl::world::lowest_point_z(p, Vec3{}, q, x_cm), -reach - 1e-12);
    }
}

// C4.1: a vehicle falling nose-low hits with the RIM of the nose, below the nose tip on
// the axis; the run is a crash at the instant that rim reaches the ground.
TEST(Phase8Conditions, NoseRimImpactIsACrashAtTheRim) {
    auto sc = scenario("drop_test.toml");
    sc.initial.q_LB = tilted(120.0 * std::numbers::pi / 180.0, 0.0);
    sc.initial.r_L.z = 8.0;
    sc.initial.v_L = {};
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(res.termination == "crashed");
    EXPECT_TRUE(res.touchdown.outcome == "crashed");
    const auto& y = res.final_state;
    const double x_cm = vtvl::world::mass_properties(sc.vehicle.mass_model, y.m_kg - sc.vehicle.dry_mass_kg).x_cm_m;
    EXPECT_NEAR(vtvl::world::lowest_structure_z(sc.vehicle.legs, y.r_L, y.q_LB, x_cm), 0.0, 1e-6);
    // The nose tip on the axis is still 0.6 sin(60 deg) = 0.52 m up.
    const double tip = y.r_L.z + vtvl::core::rotate(y.q_LB, Vec3{10.0 - x_cm, 0.0, 0.0}).z;
    EXPECT_NEAR(tip, 0.6 * std::sin(std::numbers::pi / 3.0), 1e-3);
}

// C4.1: on the legs, the structure must not reach the ground. A 10 m/s drop compresses
// the legs past the 0.2 m nozzle clearance before they bottom out (stroke 0.35 m).
TEST(Phase8Conditions, NozzleStrikeOnTheLegsIsACrash) {
    auto sc = scenario("drop_test.toml");
    sc.initial.v_L = {0.0, 0.0, -10.0};
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(res.termination == "crashed");
    EXPECT_TRUE(res.touchdown.outcome == "crashed");
    EXPECT_TRUE(has_event(res, "touchdown"));
    EXPECT_TRUE(has_event(res, "structure_strike"));
    EXPECT_FALSE(res.touchdown.within_limits);
    EXPECT_FALSE(res.touchdown.bottomed_out);
    const auto& y = res.final_state;
    const double x_cm = vtvl::world::mass_properties(sc.vehicle.mass_model, 1300.0).x_cm_m;
    EXPECT_NEAR(vtvl::world::lowest_foot_z(sc.vehicle.legs, y.r_L, y.q_LB, x_cm), -0.2, 1e-6);
}

// Regression: the gentle drop still lands, and the structure stays clear.
TEST(Phase8Conditions, GentleDropStillLands) {
    const auto res = vtvl::sim::run_simulation(scenario("drop_test.toml"), nullptr);
    EXPECT_TRUE(res.termination == "landed");
    EXPECT_FALSE(has_event(res, "structure_strike"));
}

// C2.1: keep_engine_lit is an option, off unless a scenario turns it on.
TEST(Phase8Conditions, KeepEngineLitIsOffByDefault) {
    EXPECT_FALSE(vtvl::fsw::GuidanceConfig{}.keep_engine_lit);
    for (const char* name : {"guided_hop.toml", "guided_hop_ideal.toml", "guided_landing.toml", "guided_landing_ideal.toml"}) {
        EXPECT_FALSE(scenario(name).guidance.keep_engine_lit) << name;
    }
    EXPECT_TRUE(scenario("guided_landing_wind.toml").guidance.keep_engine_lit);
}

// G1: the same seed gives a bit-identical flight in wind; another seed another flight.
TEST(Phase8Conditions, WindFlightIsReproducible) {
    auto sc = scenario("guided_landing_wind.toml");
    const auto a = vtvl::sim::run_simulation(sc, nullptr);
    const auto b = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(a.final_state.r_L.x == b.final_state.r_L.x);
    EXPECT_TRUE(a.final_state.r_L.y == b.final_state.r_L.y);
    EXPECT_TRUE(a.final_state.m_kg == b.final_state.m_kg);
    EXPECT_TRUE(a.t_end_s == b.t_end_s);
    ASSERT_TRUE(a.events.size() == b.events.size());
    for (std::size_t i = 0; i < a.events.size(); ++i) {
        EXPECT_TRUE(a.events[i].name == b.events[i].name);
        EXPECT_TRUE(a.events[i].t_s == b.events[i].t_s);
    }
    sc.seed += 1;
    const auto c = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(a.final_state.r_L.y != c.final_state.r_L.y);
}

// G1: the turbulence realisation depends only on the seed (its own stream); the
// discrete gust depends only on time.
TEST(Phase8Conditions, TurbulenceAndGustReproducible) {
    const auto w = scenario("guided_landing_wind.toml").wind;
    vtvl::world::Turbulence a(w, 7);
    vtvl::world::Turbulence b(w, 7);
    vtvl::world::Turbulence c(w, 8);
    bool differs = false;
    for (int i = 0; i < 5000; ++i) {
        ASSERT_TRUE(a.value().x == b.value().x);
        ASSERT_TRUE(a.value().z == b.value().z);
        differs = differs || a.value().x != c.value().x;
        a.step(1e-3);
        b.step(1e-3);
        c.step(1e-3);
    }
    EXPECT_TRUE(differs);
    for (double t : {31.0, 32.0, 32.7, 33.5, 35.0, 36.0}) {
        EXPECT_TRUE(vtvl::world::gust_L(w, t).x == vtvl::world::gust_L(w, t).x);
    }
    EXPECT_NEAR(vtvl::world::gust_L(w, 33.5).x, 3.0, 1e-12);  // peak at mid-gust
    EXPECT_TRUE(vtvl::world::gust_L(w, 31.9).x == 0.0);
    EXPECT_TRUE(vtvl::world::gust_L(w, 35.1).x == 0.0);
}

// C1.3: the sensitivity factor scales only the TRUE cross-flow coefficient.
TEST(Phase8Conditions, CrossflowScaleScalesTheTruthCoefficient) {
    const auto base = scenario("guided_landing_wind.toml");
    const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "vtvl_cdc_scale.toml";
    {
        std::ifstream in(kSource / "config" / "scenarios" / "guided_landing_wind.toml");
        std::stringstream text;
        text << in.rdbuf();
        std::string s = text.str();
        const std::string from = "\"../vehicles/h1.toml\"";
        s.replace(s.find(from), from.size(), "\"" + (kSource / "config" / "vehicles" / "h1.toml").generic_string() + "\"");
        std::ofstream out(tmp);
        out << s << "\n[truth_dispersion]\ncrossflow_scale = 1.5\n";
    }
    const auto scaled = vtvl::sim::load_scenario(tmp);
    std::filesystem::remove(tmp);
    EXPECT_NEAR(scaled.vehicle.aero.crossflow_drag_coefficient, 1.5 * base.vehicle.aero.crossflow_drag_coefficient, 1e-15);
    EXPECT_NEAR(scaled.vehicle.aero.planform_area_m2, 12.0, 1e-12);
    EXPECT_TRUE(scaled.vehicle.aero.cd == base.vehicle.aero.cd);  // the axial drag is unchanged
}
