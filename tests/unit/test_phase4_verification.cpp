// Phase 4 verification (V&V Plan): V-04 torque-free rigid body, V-09 mass
// properties, variable-mass spin (DYN-03), jet damping, gimbal moment, pad.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "core/frames.hpp"
#include "core/quaternion.hpp"
#include "sim/executive.hpp"
#include "unit/test_sim_support.hpp"
#include "world/mass_properties.hpp"
#include "world/rigid_body.hpp"

using vtvl::sim::RunResult;
using vtvl::sim::Scenario;
using vtvl::sim::TelemetryRow;

namespace {

class CollectRows : public vtvl::sim::TelemetrySink {
public:
    void row(const TelemetryRow& r) override { rows.push_back(r); }
    std::vector<TelemetryRow> rows;
};

// Free flight in empty space: no gravity, no air, engine never ignites.
Scenario empty_space() {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::None;
    s.atmosphere.model = vtvl::world::AtmosphereModel::None;
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 1000.0};
    s.program.ignition_time_s = 1.0e6;
    s.max_time_s = 60.0;
    s.telemetry_period_ticks = 100;
    return s;
}

double exit_radius_squared(const Scenario& s) { return s.vehicle.engine.nozzle_exit_area_m2 / std::numbers::pi; }

}  // namespace

// ---- V-09: mass properties -----------------------------------------------------
// The full/empty values themselves are compared with the independent Python
// calculation (python/vtvl/vehicle_h1.py) by python/tests/test_mass_properties.py.
// Here: internal consistency of the exact derivatives and limiting cases.
TEST(VerificationV09, ExactDerivativesMatchCentralDifferences) {
    const Scenario s = vtvl::test::h1_scenario();
    const auto& mm = s.vehicle.mass_model;
    for (const double mp : {100.0, 800.0, 1600.0, 2400.0}) {
        const double h = 0.01;
        const auto p = vtvl::world::mass_properties(mm, mp);
        const auto a = vtvl::world::mass_properties(mm, mp - h);
        const auto b = vtvl::world::mass_properties(mm, mp + h);
        EXPECT_NEAR(p.dx_cm_dm, (b.x_cm_m - a.x_cm_m) / (2 * h), 1e-9) << mp;
        EXPECT_NEAR(p.dj_roll_dm, (b.j_roll - a.j_roll) / (2 * h), 1e-9) << mp;
        EXPECT_NEAR(p.dj_transverse_dm / ((b.j_transverse - a.j_transverse) / (2 * h)), 1.0, 1e-8) << mp;
    }
}

TEST(VerificationV09, EmptyVehicleIsTheSumOfItsFixedParts) {
    const Scenario s = vtvl::test::h1_scenario();
    const auto p = vtvl::world::mass_properties(s.vehicle.mass_model, 0.0);
    EXPECT_NEAR(p.mass_kg, s.vehicle.dry_mass_kg, 1e-12);
    double jr = 0.0;
    for (const auto& part : s.vehicle.mass_model.fixed) {
        jr += part.j_roll_own;
    }
    EXPECT_NEAR(p.j_roll, jr, 1e-12);
}

TEST(VerificationV09, FullAndLandingValuesMatchTheVehicleDefinition) {
    // Rounded values printed in the baseline Vehicle Definition (computed there by
    // vehicle_h1.py). A coarse cross-check that the C++ inputs are the same vehicle.
    const Scenario s = vtvl::test::h1_scenario();
    const auto full = vtvl::world::mass_properties(s.vehicle.mass_model, 2500.0);
    const auto land = vtvl::world::mass_properties(s.vehicle.mass_model, 100.0);
    EXPECT_NEAR(full.mass_kg, 4020.0, 1e-9);
    EXPECT_NEAR(land.mass_kg, 1620.0, 1e-9);
    EXPECT_NEAR(full.x_cm_m, 3.36, 0.005);
    EXPECT_NEAR(land.x_cm_m, 4.29, 0.005);
    EXPECT_NEAR(full.j_roll, 868.0, 0.5);
    EXPECT_NEAR(land.j_roll, 505.0, 0.5);
    EXPECT_NEAR(full.j_transverse, 21500.0, 1.0);
    EXPECT_NEAR(land.j_transverse, 15790.0, 5.0);
}

// ---- V-04: torque-free axisymmetric rigid body ---------------------------------
// Constant mass, J = diag(A, B, B). With w(0) = (p, W, 0):
//   p constant;  w_y = W cos(lambda t),  w_z = -W sin(lambda t),  lambda = (B - A) p / B.
// Kinetic energy and the angular momentum vector in L are conserved.
TEST(VerificationV04, TorqueFreeAxisymmetricBodyPrecessesAnalytically) {
    Scenario s = empty_space();
    const double p = 2.0;
    const double w0 = 0.3;
    s.initial.w_B = {p, w0, 0.0};
    CollectRows rows;
    const RunResult r = vtvl::sim::run_simulation(s, &rows);
    ASSERT_EQ(r.termination, "max_time");

    const auto mp = vtvl::world::mass_properties(s.vehicle.mass_model, s.initial_propellant_kg);
    const double a = mp.j_roll;
    const double b = mp.j_transverse;
    const double lambda = (b - a) * p / b;
    const auto energy = [&](const vtvl::core::Vec3& w) { return 0.5 * (a * w.x * w.x + b * (w.y * w.y + w.z * w.z)); };
    const auto h_l = [&](const vtvl::world::VehicleState& y) {
        return vtvl::core::rotate(y.q_LB, vtvl::core::Vec3{a * y.w_B.x, b * y.w_B.y, b * y.w_B.z});
    };
    const double e0 = energy(s.initial.w_B);
    const vtvl::core::Vec3 h0 = h_l(s.initial);
    double worst_w = 0.0;
    double worst_e = 0.0;
    double worst_h = 0.0;
    for (const auto& row : rows.rows) {
        const double t = row.t_s;
        const vtvl::core::Vec3 expect{p, w0 * std::cos(lambda * t), -w0 * std::sin(lambda * t)};
        worst_w = std::max(worst_w, vtvl::core::norm(row.state.w_B - expect));
        worst_e = std::max(worst_e, std::abs(energy(row.state.w_B) / e0 - 1.0));
        worst_h = std::max(worst_h, vtvl::core::norm(h_l(row.state) - h0) / vtvl::core::norm(h0));
    }
    EXPECT_LT(worst_w, 1e-8) << "lambda = " << lambda << " rad/s";
    EXPECT_LT(worst_e, 1e-9);
    EXPECT_LT(worst_h, 1e-9);
    EXPECT_GT(rows.rows.size(), 500u);
}

// ---- DYN-03: roll of a burning vehicle (variable-mass spin) --------------------
// Thrust along the axis, pure roll. Model M-2 about the roll axis:
//   d(J w)/dt = -mdot (R_e^2 / 2) w,   dJ/dt = -mdot r_t^2 / 2
// so J w = J0 w0 (J/J0)^(R_e^2/r_t^2), i.e. w = w0 (J/J0)^(R_e^2/r_t^2 - 1).
// Because J falls, roll rate RISES (spin-up), slightly reduced by the exit-plane term.
TEST(VerificationDyn03, RollRateOfABurningVehicleFollowsTheClosedForm) {
    Scenario s = empty_space();
    s.program = {0.0, 1.0e6, 1.0};  // instant engine, full throttle from t = 0
    const double w0 = 0.5;
    s.initial.w_B = {w0, 0.0, 0.0};
    CollectRows rows;
    (void)vtvl::sim::run_simulation(s, &rows);

    const double rt2 = 0.55 * 0.55;
    const double re2 = exit_radius_squared(s);
    const double j0 = vtvl::world::mass_properties(s.vehicle.mass_model, s.initial_propellant_kg).j_roll;
    double worst = 0.0;
    double last_ratio = 0.0;
    for (const auto& row : rows.rows) {
        const double mp = row.state.m_kg - s.vehicle.dry_mass_kg;
        const double j = vtvl::world::mass_properties(s.vehicle.mass_model, mp).j_roll;
        const double expect = w0 * std::pow(j / j0, re2 / rt2 - 1.0);
        worst = std::max(worst, std::abs(row.state.w_B.x / expect - 1.0));
        EXPECT_NEAR(row.state.w_B.y, 0.0, 1e-15);
        last_ratio = row.state.w_B.x / w0;
    }
    EXPECT_LT(worst, 1e-10);
    EXPECT_GT(last_ratio, 1.2);  // spin-up: after 60 s of burning, roll rate is more than 20 % higher
}

// ---- Jet damping (M-2): pitch rate of a burning vehicle ------------------------
// Pure pitch, thrust through the CoM (no gimbal), no gravity or air:
//   d(B w)/dt = -mdot ((x_cm - x_e)^2 + R_e^2/4) w
// so  B w = B0 w0 exp(-int mdot ((x_cm - x_e)^2 + R_e^2/4) / B dt),
// evaluated here by Simpson's rule on a 1 ms grid with mass properties from M-7.
TEST(VerificationJetDamping, PitchRateDecaysAsPredicted) {
    Scenario s = empty_space();
    s.program = {0.0, 1.0e6, 1.0};
    s.max_time_s = 30.0;
    const double w0 = 0.2;
    s.initial.w_B = {0.0, w0, 0.0};
    CollectRows rows;
    (void)vtvl::sim::run_simulation(s, &rows);

    const auto& mm = s.vehicle.mass_model;
    const double mdot = 22.0;
    const double xe = s.vehicle.engine.nozzle_exit_x_m;
    const double re2 = exit_radius_squared(s);
    const double mp0 = s.initial_propellant_kg;
    const auto rate = [&](double t) {  // integrand
        const auto p = vtvl::world::mass_properties(mm, mp0 - mdot * t);
        const double d = p.x_cm_m - xe;
        return mdot * (d * d + re2 / 4.0) / p.j_transverse;
    };
    const double b0 = vtvl::world::mass_properties(mm, mp0).j_transverse;
    double worst = 0.0;
    double decay = 1.0;
    for (const auto& row : rows.rows) {
        const double t = row.t_s;
        const int n = std::max(2, 2 * static_cast<int>(std::lround(t / 2e-3)));
        double integral = 0.0;
        if (t > 0.0) {
            const double hh = t / n;
            integral = rate(0.0) + rate(t);
            for (int i = 1; i < n; ++i) {
                integral += (i % 2 == 1 ? 4.0 : 2.0) * rate(i * hh);
            }
            integral *= hh / 3.0;
        }
        const double b = vtvl::world::mass_properties(mm, row.state.m_kg - s.vehicle.dry_mass_kg).j_transverse;
        const double expect = b0 * w0 * std::exp(-integral) / b;
        worst = std::max(worst, std::abs(row.state.w_B.y / expect - 1.0));
        decay = row.state.w_B.y / w0;
    }
    EXPECT_LT(worst, 1e-9);
    EXPECT_LT(decay, 1.0);  // net effect over 30 s: jet damping beats the shrinking inertia
}

// ---- Gimbal geometry ------------------------------------------------------------
TEST(Phase4Gimbal, DeflectionGivesTheDocumentedMomentAboutTheCom) {
    Scenario s = vtvl::test::h1_scenario();
    vtvl::world::DynamicsContext c;
    c.gravity = &s.gravity;
    c.atmosphere = &s.atmosphere;  // vacuum
    c.aero = &s.vehicle.aero;
    c.engine = &s.vehicle.engine;
    c.mass_model = &s.vehicle.mass_model;
    c.dry_mass_kg = s.vehicle.dry_mass_kg;
    vtvl::world::VehicleState y = s.initial;
    y.eta = 1.0;
    const double d = std::numbers::pi / 180.0;
    const double thrust = 22.0 * 290.0 * vtvl::core::kStandardGravity;
    const double x_cm = vtvl::world::mass_properties(s.vehicle.mass_model, 2500.0).x_cm_m;

    y.gimbal_pitch = d;  // the thrust follows the ACTUAL gimbal angle (Phase 6)
    auto f = vtvl::world::evaluate_forces(y, c);
    EXPECT_NEAR(f.moment_B.x, 0.0, 1e-9);
    EXPECT_NEAR(f.moment_B.y, -thrust * x_cm * std::sin(d), 1e-8);
    EXPECT_NEAR(f.moment_B.z, 0.0, 1e-9);
    EXPECT_NEAR(vtvl::core::norm(f.thrust_B), thrust, 1e-8);

    y.gimbal_pitch = 0.0;
    y.gimbal_yaw = d;
    f = vtvl::world::evaluate_forces(y, c);
    EXPECT_NEAR(f.moment_B.y, 0.0, 1e-9);
    EXPECT_NEAR(f.moment_B.z, -thrust * x_cm * std::sin(d), 1e-8);
}

TEST(Phase4, PadHoldsAttitudeUntilLiftoffThenGimbalRotatesTheVehicle) {
    Scenario s = vtvl::test::h1_scenario();
    s.program.gimbal_pitch_rad = std::numbers::pi / 180.0;
    s.program.gimbal_start_s = 0.0;
    s.program.gimbal_end_s = 100.0;
    s.max_time_s = 4.0;
    s.telemetry_period_ticks = 1;
    CollectRows rows;
    const RunResult r = vtvl::sim::run_simulation(s, &rows);
    double t_lift = -1.0;
    for (const auto& e : r.events) {
        if (e.name == "liftoff") {
            t_lift = e.t_s;
        }
    }
    ASSERT_GT(t_lift, 0.0);
    for (const auto& row : rows.rows) {
        if (row.t_s < t_lift) {
            // Held: rates exactly zero; attitude unchanged to rounding (the quaternion is
            // renormalised every step, which may move its last bit).
            EXPECT_NEAR(vtvl::core::angle_between(row.state.q_LB, s.initial.q_LB), 0.0, 1e-15);
            EXPECT_NEAR(vtvl::core::norm(row.state.w_B), 0.0, 0.0);
        }
    }
    EXPECT_LT(rows.rows.back().state.w_B.y, 0.0);  // negative pitch moment -> negative pitch rate
    EXPECT_GT(vtvl::core::tilt_from_vertical(rows.rows.back().state.q_LB), 0.0);
}

TEST(Phase4, AxialFlightReducesToThePhase3Drag) {
    // Along the axis the body-axis model must give exactly -1/2 rho V C_A S v.
    Scenario s = vtvl::test::h1_scenario();
    const vtvl::world::AtmosphereState air{288.15, 101325.0, 1.225, 340.294};
    for (const double vx : {-120.0, 80.0}) {
        const auto a = vtvl::world::aero_force(s.vehicle.aero, air, {vx, 0.0, 0.0});
        const double cd = vtvl::world::drag_coefficient(s.vehicle.aero, std::abs(vx) / 340.294);
        EXPECT_NEAR(a.force_B.x, -0.5 * 1.225 * std::abs(vx) * vx * cd * s.vehicle.aero.reference_area_m2, 1e-9);
        EXPECT_NEAR(a.force_B.y, 0.0, 0.0);
    }
    // At 90 degrees angle of attack: pure normal force, C_N_alpha q S.
    const auto side = vtvl::world::aero_force(s.vehicle.aero, air, {0.0, 50.0, 0.0});
    EXPECT_NEAR(side.force_B.y, -0.5 * 1.225 * 2500.0 * 2.0 * s.vehicle.aero.reference_area_m2, 1e-9);
    EXPECT_NEAR(side.alpha_total_rad, std::numbers::pi / 2.0, 1e-15);
}
