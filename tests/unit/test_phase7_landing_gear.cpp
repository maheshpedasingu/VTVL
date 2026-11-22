// Phase 7a: landing legs and ground contact (model M-15; P7-01 to P7-04).
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <numbers>
#include <string>

#include "core/constants.hpp"
#include "core/frames.hpp"
#include "core/quaternion.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "world/landing_gear.hpp"
#include "world/rigid_body.hpp"

using vtvl::core::Vec3;

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

vtvl::world::LegParams legs() { return scenario("drop_test.toml").vehicle.legs; }

}  // namespace

// P7-01: z = 0 is the pad surface; a vehicle on the pad stands on its feet.
TEST(Phase7Gear, OnPadVehicleStandsWithItsFeetOnTheGround) {
    const auto sc = scenario("hop_open_loop.toml");
    const double prop = sc.initial.m_kg - sc.vehicle.dry_mass_kg;
    const double x_cm = vtvl::world::mass_properties(sc.vehicle.mass_model, prop).x_cm_m;
    EXPECT_NEAR(sc.initial.r_L.z, x_cm - sc.vehicle.legs.foot_x_m, 1e-12);
    EXPECT_NEAR(vtvl::world::lowest_foot_z(sc.vehicle.legs, sc.initial.r_L, sc.initial.q_LB, x_cm), 0.0, 1e-12);
}

TEST(Phase7Gear, SingleFootForceAndMomentByHand) {
    const auto p = legs();
    // Upright, at rest, sunk so that every foot is 2 cm into the ground.
    const double x_cm = 3.5;
    const Vec3 r{0.0, 0.0, x_cm - p.foot_x_m - 0.02};
    const auto q = vtvl::world::upright_attitude();
    const auto c = vtvl::world::ground_contact(p, r, Vec3{}, q, Vec3{}, x_cm);
    ASSERT_EQ(c.legs_in_contact, 4);
    EXPECT_NEAR(c.normal_total_n, 4.0 * p.stiffness_n_m * 0.02, 1e-6);
    // Up (local z) is body +x when upright: the force is along +x_b, no moment.
    EXPECT_NEAR(c.force_B.x, 4.0 * p.stiffness_n_m * 0.02, 1e-6);
    EXPECT_NEAR(vtvl::core::norm(c.moment_B), 0.0, 1e-6);

    // Tilt 1 deg about body axis (0, -1, 1)/sqrt2: this lowers the foot at 45 deg
    // (body +y +z) and raises the others; only that foot touches.
    const Vec3 axis = vtvl::core::normalized(Vec3{0.0, -1.0, 1.0});
    const auto qt = q * vtvl::core::from_axis_angle(axis, 1.0 * std::numbers::pi / 180.0);
    Vec3 rt{0.0, 0.0, 0.0};
    rt.z = -vtvl::world::lowest_foot_z(p, rt, qt, x_cm) - 0.01;  // lowest foot 1 cm in
    const auto c1 = vtvl::world::ground_contact(p, rt, Vec3{}, qt, Vec3{}, x_cm);
    ASSERT_EQ(c1.legs_in_contact, 1);
    EXPECT_NEAR(c1.compression_m[0], 0.01, 1e-12);
    const Vec3 pb = vtvl::world::foot_position_B(p, 0, x_cm);
    const Vec3 f_B = vtvl::core::inverse_rotate(qt, Vec3{0.0, 0.0, p.stiffness_n_m * 0.01});
    const Vec3 m_expected = vtvl::core::cross(pb, f_B);
    EXPECT_NEAR(c1.moment_B.x, m_expected.x, 1e-9);
    EXPECT_NEAR(c1.moment_B.y, m_expected.y, 1e-9);
    EXPECT_NEAR(c1.moment_B.z, m_expected.z, 1e-9);
}

TEST(Phase7Gear, ForceIsContinuousAtFirstContactAndTheFootCannotPull) {
    const auto p = legs();
    const auto q = vtvl::world::upright_attitude();
    const double x_cm = 3.5;
    const double h0 = x_cm - p.foot_x_m;
    // 1 micrometre in, descending at 2 m/s: the damping ramp keeps the force tiny.
    const auto c = vtvl::world::ground_contact(p, Vec3{0, 0, h0 - 1e-6}, Vec3{0, 0, -2.0}, q, Vec3{}, x_cm);
    const double expected = 4.0 * (p.stiffness_n_m * 1e-6 + p.damping_n_s_m * 2.0 * 1e-6 / p.damping_ramp_m);
    EXPECT_NEAR(c.normal_total_n, expected, 1e-7);  // h0 - 1e-6 is not exact in binary
    EXPECT_LT(expected, 20.0);  // 20 N against ~28 kN of weight: no jump at contact
    // Rising fast out of a shallow compression: the damper would pull; N is clipped at 0.
    const auto up = vtvl::world::ground_contact(p, Vec3{0, 0, h0 - 0.01}, Vec3{0, 0, 3.0}, q, Vec3{}, x_cm);
    EXPECT_NEAR(up.normal_total_n, 0.0, 0.0);
}

TEST(Phase7Gear, FrictionOpposesSlidingAndVanishesWithoutIt) {
    const auto p = legs();
    const auto q = vtvl::world::upright_attitude();
    const double x_cm = 3.5;
    const Vec3 r{0, 0, x_cm - p.foot_x_m - 0.05};
    const auto still = vtvl::world::ground_contact(p, r, Vec3{}, q, Vec3{}, x_cm);
    const Vec3 still_L = vtvl::core::rotate(q, still.force_B);
    EXPECT_NEAR(still_L.x, 0.0, 1e-9);
    EXPECT_NEAR(still_L.y, 0.0, 1e-9);
    const auto slide = vtvl::world::ground_contact(p, r, Vec3{1.0, -0.5, 0.0}, q, Vec3{}, x_cm);
    const Vec3 f_L = vtvl::core::rotate(q, slide.force_B);
    EXPECT_LT(f_L.x, 0.0);
    EXPECT_GT(f_L.y, 0.0);
    EXPECT_NEAR(f_L.y / f_L.x, -0.5, 1e-12);  // exactly opposite the sliding direction
    const double mu_n = p.friction_coefficient * slide.normal_total_n;
    EXPECT_LT(std::hypot(f_L.x, f_L.y), mu_n);  // never more than Coulomb
    EXPECT_GT(std::hypot(f_L.x, f_L.y), 0.97 * mu_n);  // close to it at 1.1 m/s
}

TEST(Phase7Gear, DropTouchesDownAtTheExpectedSpeedAndSettles) {
    const auto sc = scenario("drop_test.toml");
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    const auto& td = res.touchdown;
    ASSERT_TRUE(td.occurred);
    // Vacuum, from 5 cm at 1.5 m/s: v^2 = 1.5^2 + 2 g h (g varies by 1e-6 over 5 m).
    EXPECT_NEAR(td.vertical_speed_m_s, std::sqrt(1.5 * 1.5 + 2.0 * vtvl::core::kStandardGravity * 0.05), 1e-5);
    EXPECT_NEAR(td.tilt_rad, 0.0, 1e-15);
    EXPECT_TRUE(res.termination == "landed");
    EXPECT_TRUE(td.within_limits);
    EXPECT_FALSE(td.bottomed_out);
    // Static compression m g / (4 k) after settling.
    const double prop = res.final_state.m_kg - sc.vehicle.dry_mass_kg;
    const double x_cm = vtvl::world::mass_properties(sc.vehicle.mass_model, prop).x_cm_m;
    const double static_d = res.final_state.m_kg * vtvl::core::kStandardGravity / (4.0 * sc.vehicle.legs.stiffness_n_m);
    EXPECT_NEAR(-vtvl::world::lowest_foot_z(sc.vehicle.legs, res.final_state.r_L, res.final_state.q_LB, x_cm),
                static_d, 1e-4);
}

// At rest on the legs the contact force is a sensed force: the ideal accelerometer
// reads +g along the body axis, as on the pad.
TEST(Phase7Gear, RestingVehicleSensesTheGroundReaction) {
    const auto sc = scenario("drop_test.toml");
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    vtvl::world::DynamicsContext ctx;
    ctx.gravity = &sc.gravity;
    ctx.atmosphere = &sc.atmosphere;
    ctx.aero = &sc.vehicle.aero;
    ctx.rcs = &sc.vehicle.rcs;
    ctx.mass_model = &sc.vehicle.mass_model;
    ctx.dry_mass_kg = sc.vehicle.dry_mass_kg;
    ctx.engine = &sc.vehicle.engine;
    ctx.legs = &sc.vehicle.legs;
    ctx.contact_enabled = true;
    const auto f = vtvl::world::evaluate_forces(res.final_state, ctx);
    EXPECT_NEAR(f.force_B.x / res.final_state.m_kg, vtvl::core::kStandardGravity, 0.01);
}

// Without the contact model the first foot reaching the ground ends the run, at the
// instant the lowest foot is at z = 0.
TEST(Phase7Gear, WithoutContactTheFirstFootEndsTheRun) {
    auto sc = scenario("drop_test.toml");
    sc.landing_contact = false;
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(res.termination == "ground_contact");
    const double prop = res.final_state.m_kg - sc.vehicle.dry_mass_kg;
    const double x_cm = vtvl::world::mass_properties(sc.vehicle.mass_model, prop).x_cm_m;
    EXPECT_NEAR(vtvl::world::lowest_foot_z(sc.vehicle.legs, res.final_state.r_L, res.final_state.q_LB, x_cm), 0.0,
                1e-7);
    EXPECT_TRUE(res.touchdown.occurred);
    EXPECT_TRUE(res.touchdown.outcome.empty());
}

// A gentle touchdown with legs too short for it: within the speed limits, but the
// legs bottom out, so the landing is outside the limits.
TEST(Phase7Gear, BottomingOutFailsAnOtherwiseGentleLanding) {
    auto sc = scenario("drop_test.toml");
    sc.vehicle.legs.stroke_m = 0.05;  // the drop compresses the legs about 0.10 m
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    const auto& td = res.touchdown;
    EXPECT_LT(td.vertical_speed_m_s, sc.vehicle.td_max_vertical_speed_m_s);
    EXPECT_TRUE(td.bottomed_out);
    EXPECT_GT(td.max_compression_m, 0.05);
    EXPECT_FALSE(td.within_limits);
}
