// Phase 6a: actuator models (M-8; PRP-05 gimbal, PRP-06 RCS).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>
#include <vector>

#include "core/constants.hpp"
#include "core/rk4.hpp"
#include "sim/executive.hpp"
#include "unit/test_sim_support.hpp"
#include "world/rigid_body.hpp"

using vtvl::sim::Scenario;
using vtvl::sim::TelemetryRow;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

class CollectRows : public vtvl::sim::TelemetrySink {
public:
    void row(const TelemetryRow& r) override { rows.push_back(r); }
    std::vector<TelemetryRow> rows;
};

// A context for integrating the state directly (no executive).
struct Rig {
    Scenario s = vtvl::test::h1_scenario();
    vtvl::world::DynamicsContext c;
    Rig() {
        c.gravity = &s.gravity;
        c.atmosphere = &s.atmosphere;
        c.aero = &s.vehicle.aero;
        c.engine = &s.vehicle.engine;
        c.mass_model = &s.vehicle.mass_model;
        c.rcs = &s.vehicle.rcs;
        c.dry_mass_kg = s.vehicle.dry_mass_kg;
        c.engine_dynamics = vtvl::world::EngineDynamics::FirstOrder;
        s.gravity.model = vtvl::world::GravityModel::None;
    }
};

}  // namespace

// ---- V-10 (gimbal): step response of the actuator --------------------------------
// A 2 deg step with tau = 0.05 s and rate limit 20 deg/s: the rate limit applies
// while (2 - delta)/tau > 20 deg/s, i.e. until delta = 2 - 20 x 0.05 = 1 deg at
// t = 1/20 = 0.05 s; then delta = 2 - exp(-(t - 0.05)/0.05) deg.
TEST(VerificationV10Gimbal, StepFollowsRateLimitThenFirstOrderLag) {
    Rig rig;
    rig.c.on_pad = true;  // only the actuator moves
    rig.c.gimbal_pitch_rad = 2.0 * kDeg;
    rig.c.gimbal_yaw_rad = -2.0 * kDeg;
    vtvl::world::VehicleState y = rig.s.initial;
    const auto f = [&](double, const vtvl::world::VehicleState& x) { return vtvl::world::vehicle_derivative(x, rig.c); };
    const double h = 1e-3;
    double worst = 0.0;
    for (int k = 1; k <= 400; ++k) {
        y = vtvl::core::rk4_step(f, 0.0, y, h);
        const double t = k * h;
        const double expect = (t <= 0.05) ? 20.0 * t : 2.0 - std::exp(-(t - 0.05) / 0.05);
        worst = std::max(worst, std::abs(y.gimbal_pitch / kDeg - expect));
        worst = std::max(worst, std::abs(-y.gimbal_yaw / kDeg - expect));
    }
    // The kink at t = 0.05 s falls exactly on a step boundary, so RK4 is exact
    // for the ramp and fourth-order for the exponential.
    EXPECT_LT(worst, 1e-9);
}

// ---- RCS (PRP-06) ----------------------------------------------------------------
namespace {
Scenario coasting_in_space() {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::None;
    s.atmosphere.model = vtvl::world::AtmosphereModel::None;
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 1000.0};
    s.program.ignition_time_s = 1.0e6;  // engine never fires
    s.max_time_s = 1.0;
    s.telemetry_period_ticks = 10;
    return s;
}

}  // namespace

TEST(Phase6Rcs, PulsesGiveTheExpectedRollRateAndGasUse) {
    Rig rig;
    rig.s.initial.r_L = {0.0, 0.0, 1000.0};
    vtvl::world::VehicleState y = rig.s.initial;
    const auto f = [&](double, const vtvl::world::VehicleState& x) { return vtvl::world::vehicle_derivative(x, rig.c); };
    const double h = 1e-3;
    // 100 cycles of 10 ms, firing +roll for the first 5 ms of each (the minimum).
    double impulse = 0.0;
    for (int cycle = 0; cycle < 100; ++cycle) {
        for (int k = 0; k < 10; ++k) {
            rig.c.rcs_firing = (k < 5) ? 1 : 0;
            impulse += (k < 5) ? 2.0 * 50.0 * 0.6 * h : 0.0;
            y = vtvl::core::rk4_step(f, 0.0, y, h);
        }
    }
    EXPECT_NEAR(impulse, 30.0, 1e-9);  // 100 pulses x 0.30 N m s
    const double flow = 2.0 * 50.0 / (70.0 * vtvl::core::kStandardGravity);
    EXPECT_NEAR(20.0 - y.rcs_gas_kg, flow * 0.5, 1e-12);  // 0.5 s of firing in total
    EXPECT_NEAR(rig.s.initial.m_kg - y.m_kg, flow * 0.5, 1e-9);  // rounding on a 4020 kg total
    // Roll: J dw/dt = torque (no engine flow, so no dJ/dt or jet-damping terms).
    // J changes by < 1e-4 relative as gas is used, so w = impulse / J to that level.
    const double j = vtvl::world::mass_properties(rig.s.vehicle.mass_model, 2500.0).j_roll;
    EXPECT_NEAR(y.w_B.x / (impulse / j), 1.0, 1e-4);
    EXPECT_NEAR(y.w_B.y, 0.0, 1e-15);  // a pure couple: no other axis, no translation
    EXPECT_NEAR(vtvl::core::norm(y.v_L), 0.0, 1e-15);
}

TEST(Phase6Rcs, GasRunsOutAndTheTorqueStops) {
    Rig rig;
    vtvl::world::VehicleState y = rig.s.initial;
    y.rcs_gas_kg = 0.001;  // 7 ms of firing
    rig.c.rcs_firing = -1;
    const auto f = [&](double, const vtvl::world::VehicleState& x) { return vtvl::world::vehicle_derivative(x, rig.c); };
    for (int k = 0; k < 50; ++k) {
        y = vtvl::core::rk4_step(f, 0.0, y, 1e-3);
        y.rcs_gas_kg = std::max(0.0, y.rcs_gas_kg);  // as the executive does
    }
    EXPECT_NEAR(y.rcs_gas_kg, 0.0, 0.0);
    const double w_end = y.w_B.x;
    EXPECT_LT(w_end, 0.0);  // it did fire, in the negative direction
    y = vtvl::core::rk4_step(f, 0.0, y, 1e-3);
    EXPECT_NEAR(y.w_B.x, w_end, 0.0);  // empty: no more torque
}

TEST(Phase6Rcs, RequestsBelowTheMinimumOnTimeDoNotFireThroughTheExecutive) {
    // 0.5 s window, a request every 10 ms cycle: 4 ms (below the 5 ms minimum
    // on-time) must not fire at all; 5 ms fires 50 pulses of 0.30 N m s.
    const auto roll_rate = [](double on_time) {
        Scenario s = coasting_in_space();
        s.program.gimbal_start_s = 0.0;
        s.program.gimbal_end_s = 0.5;
        s.program.rcs_on_time_s = on_time;
        const auto r = vtvl::sim::run_simulation(s, nullptr);
        return std::make_pair(r.final_state.w_B.x, 20.0 - r.final_state.rcs_gas_kg);
    };
    const auto below = roll_rate(0.004);
    EXPECT_NEAR(below.first, 0.0, 0.0);
    EXPECT_NEAR(below.second, 0.0, 0.0);
    const auto at = roll_rate(-0.005);
    const double j = vtvl::world::mass_properties(vtvl::test::h1_scenario().vehicle.mass_model, 2500.0).j_roll;
    EXPECT_NEAR(at.first / (-50.0 * 0.30 / j), 1.0, 1e-4);
    EXPECT_NEAR(at.second, 50 * 0.005 * 2.0 * 50.0 / (70.0 * vtvl::core::kStandardGravity), 1e-12);
}

TEST(Phase6, OpenLoopGimbalPulsePassesTheRateCheckAndTheActuatorLags) {
    Scenario s = vtvl::test::h1_scenario();
    s.engine_dynamics = vtvl::world::EngineDynamics::FirstOrder;
    s.program.gimbal_pitch_rad = 1.0 * kDeg;
    s.program.gimbal_start_s = 4.0;
    s.program.gimbal_end_s = 4.5;
    s.max_time_s = 5.0;
    s.telemetry_period_ticks = 1;
    CollectRows rows;
    const auto r = vtvl::sim::run_simulation(s, &rows);
    EXPECT_NEAR(r.rejected_commands, 0, 0);
    double peak = 0.0;
    double at_4_01 = 0.0;
    for (const auto& row : rows.rows) {
        peak = std::max(peak, row.state.gimbal_pitch);
        if (std::abs(row.t_s - 4.01) < 1e-9) {
            at_4_01 = row.state.gimbal_pitch;
        }
        EXPECT_LE(std::abs(row.state.gimbal_pitch), 6.0 * kDeg);
    }
    EXPECT_GT(peak, 0.95 * kDeg);    // reaches (almost) the target
    EXPECT_LT(peak, 1.0 * kDeg + 1e-12);
    EXPECT_LT(at_4_01, 0.2 * kDeg);  // 10 ms after the first command: still on its way
}
