// Phase RB, increment RB-a: the booster as a rigid body (docs/specs/RB_6DOF_BOOSTER_RECOVERY.md).
//   - mass properties: dry shell and settled propellant (closed forms);
//   - the aerodynamic load: zero angle of attack is the 3-DoF drag; tail-first flight is stable;
//   - Euler's equations: torque-free axisymmetric precession (RB-08(c));
//   - attitude_along and the table interpolation; invalid bodies are refused.
// The 3-DoF reproduction (RB-08(a)) and the Python reference (RB-08(b)) are tested from Python
// (python/tests/test_booster6dof.py). All body and aero values are UNRESOLVED placeholders.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>

#include "orbit/booster6dof.hpp"
#include "orbit/booster6dof_guided.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;

recovery::Booster booster() {
    recovery::Booster b;
    b.dry = 135031.770695;
    b.isp_sl = 311.0;
    b.isp_vac = 340.0;
    b.liftoff_rated_thrust = 4.25e7;
    return b;
}

TEST(PhaseRB_Booster6dof, MassPropertiesDryAndWithPropellant) {
    const auto b = booster();
    const recovery6::Body body;
    const double R = 0.5 * b.diameter;
    const auto dry = recovery6::mass_properties(b, body, b.dry);
    EXPECT_NEAR(dry.x_cg, body.x_cg_dry, 0.0);
    EXPECT_NEAR(dry.i_axial, b.dry * R * R, 1e-6 * dry.i_axial);
    EXPECT_NEAR(dry.i_trans, b.dry * (0.5 * R * R + body.length * body.length / 12.0), 1e-9 * dry.i_trans);
    const auto full = recovery6::mass_properties(b, body, b.dry + 100e3);
    const double h = 100e3 / (body.propellant_density * std::numbers::pi * R * R);
    EXPECT_NEAR(full.x_cg, (b.dry * body.x_cg_dry + 100e3 * 0.5 * h) / (b.dry + 100e3), 1e-9);
    EXPECT_LT(full.x_cg, dry.x_cg);
}

TEST(PhaseRB_Booster6dof, ZeroAlphaIsDragAndTailFirstIsStable) {
    const auto b = booster();
    const recovery6::Body body;
    const auto mp = recovery6::mass_properties(b, body, b.dry + 50e3);
    const auto a0 = recovery6::aero_load(b, body, mp, {-300.0, 0.0, 0.0}, 0.5, 300.0);
    EXPECT_NEAR(a0.alpha, 0.0, 0.0);
    EXPECT_NEAR(a0.force_b.x, 0.5 * 0.5 * 300.0 * 300.0 * b.area() * 1.0, 1e-6);
    EXPECT_NEAR(a0.moment_b.y, 0.0, 0.0);
    const auto a1 = recovery6::aero_load(b, body, mp, {-300.0, 0.0, 10.0}, 0.4, 300.0);
    EXPECT_GT(a1.alpha, 0.0);
    EXPECT_GT(a1.moment_b.y, 0.0);   // restoring: the axis turns back into the flow
}

TEST(PhaseRB_Booster6dof, TorqueFreeAxisymmetricPrecession) {
    const auto b = booster();
    const recovery6::Body body;
    const auto mp = recovery6::mass_properties(b, body, b.dry + 30e3);
    Vec3 w{0.2, 0.05, 0.0};
    const double lam = (mp.i_axial - mp.i_trans) / mp.i_trans * w.x;
    const double h = 1e-3;
    const int n = 7300;
    for (int k = 0; k < n; ++k) {
        auto f = [&](const Vec3& x) { return recovery6::omega_dot(mp, x, {0.0, 0.0, 0.0}); };
        const Vec3 k1 = f(w);
        const Vec3 k2 = f(w + (0.5 * h) * k1);
        const Vec3 k3 = f(w + (0.5 * h) * k2);
        const Vec3 k4 = f(w + h * k3);
        w = w + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    }
    const double T = h * n;
    EXPECT_NEAR(w.x, 0.2, 1e-12);
    EXPECT_NEAR(w.y, 0.05 * std::cos(lam * T), 1e-9);
    EXPECT_NEAR(w.z, 0.05 * std::sin(lam * T), 1e-9);
}

TEST(PhaseRB_Booster6dof, AttitudeAlongAndTables) {
    const Vec3 u = normalized(Vec3{0.3, -0.4, 0.86});
    const Vec3 x = vtvl::core::rotate(recovery6::attitude_along(u), {1.0, 0.0, 0.0});
    EXPECT_NEAR(norm(x - u), 0.0, 1e-14);
    const Vec3 back = vtvl::core::rotate(recovery6::attitude_along({-1.0, 0.0, 0.0}), {1.0, 0.0, 0.0});
    EXPECT_NEAR(back.x, -1.0, 1e-14);
    const recovery6::Table t{{0.5, 1.5}, {1.0, 3.0}};
    EXPECT_NEAR(t.at(0.0), 1.0, 0.0);
    EXPECT_NEAR(t.at(1.0), 2.0, 0.0);
    EXPECT_NEAR(t.at(9.0), 3.0, 0.0);
}

bool throws(recovery6::Body body) {
    try {
        body.validate(4.5);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

TEST(PhaseRB_Booster6dof, InvalidBodiesAreRefused) {
    recovery6::Body body;
    body.length = 5.0;
    EXPECT_TRUE(throws(body));
    body = {};
    body.x_cp = {{0.0}, {80.0}};
    EXPECT_TRUE(throws(body));
    body = {};
    body.ca = {{1.0, 0.5}, {1.0, 1.0}};
    EXPECT_TRUE(throws(body));
}

TEST(PhaseRB_Booster6dof, GimbalTorqueHasTheAllocatedSign) {
    // RB-b: no air, an engine lit: a +z gimbal deflection gives a +y torque (the allocation relies on it).
    const auto b = booster();
    const recovery6::Body body;
    const recovery6::Actuation act;
    const double m = b.dry + 50e3;
    const auto mp = recovery6::mass_properties(b, body, m);
    recovery6::Inputs in;
    in.gimbal_z = 0.05;
    const recovery6::Command c{{1.0, 0.0, 0.0}, 0.3, 1e9};
    const recovery6::X x{7.0e6, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, m, 0.0};   // 622 km: no air
    const auto d = recovery6::rhs_inputs(b, body, act, {}, c, in, x);
    EXPECT_GT(d[11], 0.0);
    EXPECT_NEAR(d[12], 0.0, 1e-12);
    const double f_over_i = d[11] * mp.i_trans / (mp.x_cg * std::sin(0.05));   // = thrust
    EXPECT_GT(f_over_i, 0.0);
    recovery6::Inputs zero;
    const auto d0 = recovery6::rhs_inputs(b, body, act, {}, c, zero, x);
    EXPECT_NEAR(d0[11], 0.0, 1e-15);
}

TEST(PhaseRB_Booster6dof, AeroFeedForwardCancelsTheModelledMomentAndIsOffByDefault) {
    // DC-3 glide study (G-A2 candidate): with the attitude on its command and no rates, the PD loop asks for no torque,
    // so the aerodynamic moment is left uncancelled; with aero_feedforward the fins (fast, unsaturated here) cancel it.
    const auto b = booster();
    const recovery6::Body body;
    recovery6::Actuation act;
    EXPECT_FALSE(act.aero_feedforward);
    act.fin_tau = 1e-9;          // the actuator reaches its target in one period, so the target is what is checked
    act.fin_rate_deg_s = 1e6;
    const double m = b.dry + 30e3;
    const double R = 6378137.0 + 20000.0;
    const double wr = 7.292115e-5 * R;   // the air turns with the Earth: the air velocity is (-500, 0, 30)
    const recovery6::X x{R, 0.0, 0.0, -500.0, wr, 30.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, m, 0.0};
    const recovery6::Command c{{1.0, 0.0, 0.0}, 0.0, 0.0};
    const Vec3 u_cmd{1.0, 0.0, 0.0};
    recovery6::ControlStats st;
    double ss = 0.0;
    const auto off = recovery6::control_step(b, body, act, {}, c, u_cmd, x, {}, act.control_period, false, st, ss);
    const auto d_off = recovery6::rhs_inputs(b, body, act, {}, c, off, x);
    EXPECT_GT(std::abs(d_off[11]), 1e-4);   // the uncancelled aerodynamic moment turns the body
    act.aero_feedforward = true;
    const auto on = recovery6::control_step(b, body, act, {}, c, u_cmd, x, {}, act.control_period, false, st, ss);
    const auto d_on = recovery6::rhs_inputs(b, body, act, {}, c, on, x);
    EXPECT_LT(std::abs(d_on[11]), 1e-6 * std::abs(d_off[11]));
    EXPECT_LT(std::abs(d_on[12]), 1e-12 + 1e-6 * std::abs(d_off[11]));
    EXPECT_GT(std::abs(on.fin_z), 0.0);
}

TEST(PhaseRB_Booster6dof, GlideCorrectionsAreTheGuidedDefaultsAndTheControllerDefaultIsUnchanged) {
    // G-A1 and G-A2 adopted 2026-12-06 for the guided flight; the RB-b controller (replays) keeps its own default.
    const recovery6::Glide glide;
    EXPECT_TRUE(glide.body_force_predictor);
    EXPECT_TRUE(glide.aero_feedforward);
    const recovery6::Actuation act;
    EXPECT_FALSE(act.aero_feedforward);
}

}  // namespace
