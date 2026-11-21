// Phase 3 verification (V&V Plan): V-07 atmosphere, V-08 drag, V-10 engine
// actuator dynamics, plus pressure thrust and drag-table checks.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "core/constants.hpp"
#include "sim/executive.hpp"
#include "unit/test_sim_support.hpp"
#include "world/aero.hpp"
#include "world/atmosphere.hpp"
#include "world/engine.hpp"

using vtvl::sim::RunResult;
using vtvl::sim::Scenario;
using vtvl::sim::TelemetryRow;

namespace {

constexpr double kR0 = 6356766.0;
constexpr double kG0 = vtvl::core::kStandardGravity;

class CollectRows : public vtvl::sim::TelemetrySink {
public:
    void row(const TelemetryRow& r) override { rows.push_back(r); }
    std::vector<TelemetryRow> rows;
};

double event_time(const RunResult& r, const std::string& name) {
    for (const auto& e : r.events) {
        if (e.name == name) {
            return e.t_s;
        }
    }
    return -1.0;
}

// Geometric altitude for a geopotential altitude H (inverse of H = r0 z / (r0 + z)).
double geometric_from_geopotential(double h) { return kR0 * h / (kR0 - h); }

}  // namespace

// ---- V-07: atmosphere against published values ------------------------------
// Published layer-base values of the U.S. Standard Atmosphere (identical in the
// 1962 and 1976 standards at and below 51 km), printed to 6 significant digits:
// base pressures [Pa] and temperatures [K].
TEST(VerificationV07, LayerBasesMatchPublishedValues) {
    struct Base {
        double h_m;
        double t_k;
        double p_pa;
    };
    const std::array<Base, 6> published{{{0.0, 288.15, 101325.0},
                                         {11000.0, 216.65, 22632.1},
                                         {20000.0, 216.65, 5474.89},
                                         {32000.0, 228.65, 868.019},
                                         {47000.0, 270.65, 110.906},
                                         {51000.0, 270.65, 66.9389}}};
    for (const Base& b : published) {
        const auto s = vtvl::world::ussa1976_state(geometric_from_geopotential(b.h_m), kR0);
        EXPECT_NEAR(s.temperature_k, b.t_k, 1e-9) << "H = " << b.h_m;
        // 5e-6 relative: the published values are rounded to 6 significant digits.
        EXPECT_NEAR(s.pressure_pa / b.p_pa, 1.0, 5e-6) << "H = " << b.h_m;
    }
}

TEST(VerificationV07, EachLayerEquationReachesTheNextLayersBasePressure) {
    // Evaluated 1 mm (geopotential) below each base, the lower layer's equations
    // must reproduce the stored base pressure of the next layer: this checks the
    // equations and the stored constants against each other.
    const auto& layers = vtvl::world::ussa1976::kLayers;
    for (std::size_t i = 1; i < layers.size(); ++i) {
        const double z = geometric_from_geopotential(layers[i].base_h_m - 1e-3);
        const auto s = vtvl::world::ussa1976_state(z, kR0);
        EXPECT_NEAR(s.pressure_pa / layers[i].base_p_pa, 1.0, 2e-6) << "layer " << i;
        EXPECT_NEAR(s.temperature_k, layers[i].base_t_k, 1e-5) << "layer " << i;
    }
}

TEST(VerificationV07, SeaLevelDensityAndSpeedOfSound) {
    const auto s = vtvl::world::ussa1976_state(0.0, kR0);
    EXPECT_NEAR(s.density_kg_m3, 1.2250, 5e-5);     // USSA-1976 tabulated 1.2250 kg/m^3
    EXPECT_NEAR(s.speed_of_sound_m_s, 340.294, 5e-4);  // USSA-1976 tabulated 340.294 m/s
}

TEST(VerificationV07, PressureFallsMonotonicallyAndIsVacuumAbove86km) {
    double prev = 1e9;
    for (double z = 0.0; z <= 86000.0; z += 50.0) {
        const double p = vtvl::world::ussa1976_state(z, kR0).pressure_pa;
        EXPECT_LT(p, prev) << "z = " << z;
        prev = p;
    }
    EXPECT_NEAR(vtvl::world::ussa1976_state(90000.0, kR0).pressure_pa, 0.0, 0.0);
}

// ---- Engine: pressure thrust ---------------------------------------------------
TEST(Phase3Engine, PressureThrustAtSeaLevelAndClampAtLowThrottle) {
    const Scenario s = vtvl::test::h1_scenario();
    const auto& e = s.vehicle.engine;
    const double c_vac = 290.0 * kG0;
    const auto full = vtvl::world::engine_output(e, 1.0, 101325.0, true);
    EXPECT_NEAR(full.thrust_n, 22.0 * c_vac - 101325.0 * 0.06, 1e-9);  // Vehicle Definition: 56.5 kN
    EXPECT_NEAR(full.mass_flow_kg_s, 22.0, 0.0);
    // At 5 % throttle at sea level the pressure term exceeds momentum thrust:
    // thrust is clamped to zero, but propellant still flows (tail-off is not free).
    const auto low = vtvl::world::engine_output(e, 0.05, 101325.0, true);
    EXPECT_NEAR(low.thrust_n, 0.0, 0.0);
    EXPECT_NEAR(low.mass_flow_kg_s, 1.1, 1e-12);
    const auto vac = vtvl::world::engine_output(e, 1.0, 0.0, true);
    EXPECT_NEAR(vac.thrust_n, 22.0 * c_vac, 1e-9);
}

TEST(Phase3Aero, DragTableInterpolatesAndClamps) {
    const Scenario s = vtvl::test::h1_scenario();
    EXPECT_NEAR(vtvl::world::drag_coefficient(s.vehicle.drag, 1.0), 1.10, 1e-12);
    EXPECT_NEAR(vtvl::world::drag_coefficient(s.vehicle.drag, -1.0), 0.75, 0.0);
    EXPECT_NEAR(vtvl::world::drag_coefficient(s.vehicle.drag, 9.0), 0.80, 0.0);
}

// ---- V-08: fall with quadratic drag in constant air ----------------------------
// Exact (from rest, constant g, rho, C_D, m):
//   v(t) = -v_t tanh(g t / v_t),  z(t) = z0 - (v_t^2 / g) ln cosh(g t / v_t),
//   v_t = sqrt(2 m g / (rho C_D S)).
TEST(VerificationV08, DragFallMatchesTanhSolution) {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::Constant;
    s.atmosphere.model = vtvl::world::AtmosphereModel::Constant;
    s.atmosphere.constant = {288.15, 101325.0, 1.225, 340.294};
    s.vehicle.drag.mach = {0.0};
    s.vehicle.drag.cd = {0.8};
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 100000.0};
    s.program.ignition_time_s = 1.0e6;
    s.max_time_s = 300.0;  // about 11 time constants v_t / g
    s.telemetry_period_ticks = 100;
    CollectRows rows;
    (void)vtvl::sim::run_simulation(s, &rows);

    const double m = s.initial.m_kg;
    const double area = s.vehicle.drag.reference_area_m2;
    const double vt = std::sqrt(2.0 * m * kG0 / (1.225 * 0.8 * area));
    double worst_v = 0.0;
    double worst_z = 0.0;
    for (const auto& r : rows.rows) {
        const double x = kG0 * r.t_s / vt;
        worst_v = std::max(worst_v, std::abs(r.state.v_L.z - (-vt * std::tanh(x))));
        worst_z = std::max(worst_z, std::abs(r.state.r_L.z - (100000.0 - vt * vt / kG0 * std::log(std::cosh(x)))));
    }
    EXPECT_LT(worst_v, 1e-8) << "v_t = " << vt << " m/s";
    EXPECT_LT(worst_z, 1e-6);
    EXPECT_NEAR(-rows.rows.back().state.v_L.z / vt, 1.0, 1e-4);  // V-08 criterion: terminal velocity
}

// ---- V-10: engine actuator dynamics --------------------------------------------
// Start command at t = 0, ignition after 0.5 s. With tau = 0.15 s and slew
// 0.5 /s, the throttle ramps at the slew limit until (1 - eta)/tau = 0.5, i.e.
// eta = 0.925 at t = 0.5 + 0.925/0.5 = 2.35 s, then approaches 1 exponentially:
//   eta(t) = 1 - 0.075 exp(-(t - 2.35)/0.15).
// Cut-off at t = 5: ramp down at the slew limit to eta = 0.075 (t = 6.85 s),
// then eta = 0.075 exp(-(t - 6.85)/0.15), reaching 1e-6 at t = 8.5336 s.
TEST(VerificationV10, ThrottleFollowsSlewThenFirstOrderResponse) {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::None;
    s.engine_dynamics = vtvl::world::EngineDynamics::FirstOrder;
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 1000.0};
    s.program = {0.0, 5.0, 1.0, {0.0, 0.0, 1.0}};
    s.max_time_s = 10.0;
    s.telemetry_period_ticks = 1;
    CollectRows rows;
    const RunResult r = vtvl::sim::run_simulation(s, &rows);

    const auto expected = [](double t) {
        if (t <= 0.5) return 0.0;
        if (t <= 2.35) return 0.5 * (t - 0.5);
        if (t <= 5.0) return 1.0 - 0.075 * std::exp(-(t - 2.35) / 0.15);
        const double eta5 = 1.0 - 0.075 * std::exp(-(5.0 - 2.35) / 0.15);
        const double t_knee = 5.0 + (eta5 - 0.075) / 0.5;
        if (t <= t_knee) return eta5 - 0.5 * (t - 5.0);
        return 0.075 * std::exp(-(t - t_knee) / 0.15);
    };
    double worst = 0.0;
    for (const auto& row : rows.rows) {
        if (row.engine_mode == vtvl::world::EngineMode::Off && row.t_s > 5.0) {
            break;  // after engine_off the throttle is snapped to exactly 0
        }
        worst = std::max(worst, std::abs(row.state.eta - expected(row.t_s)));
    }
    EXPECT_LT(worst, 1e-8);
    EXPECT_NEAR(event_time(r, "ignition"), 0.5, 0.0);
    EXPECT_NEAR(event_time(r, "shutdown"), 5.0, 0.0);
    // engine_off at the first tick after eta <= 1e-6 (analytic crossing 8.5336 s)
    EXPECT_GT(event_time(r, "engine_off"), 8.5336);
    EXPECT_LT(event_time(r, "engine_off"), 8.5336 + 0.0011);
}

TEST(VerificationV03, TsiolkovskyHoldsWithEngineDynamicsInVacuum) {
    // In vacuum T = mdot c exactly, so delta-v = c ln(m0/m1) for ANY throttle
    // history, including start-up and tail-off.
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::None;
    s.engine_dynamics = vtvl::world::EngineDynamics::FirstOrder;
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 1000.0};
    s.program = {0.0, 30.0, 0.7, {0.0, 0.0, 1.0}};
    s.max_time_s = 40.0;
    const RunResult r = vtvl::sim::run_simulation(s, nullptr);
    const double dv_exact = 290.0 * kG0 * std::log(s.initial.m_kg / r.final_state.m_kg);
    EXPECT_NEAR(r.final_state.v_L.z / dv_exact, 1.0, 1e-9);
}

TEST(Phase3, HopLiftsOffWhenRampedThrustExceedsWeight) {
    Scenario s = vtvl::test::h1_scenario();
    s.atmosphere.model = vtvl::world::AtmosphereModel::Ussa1976;
    s.engine_dynamics = vtvl::world::EngineDynamics::FirstOrder;
    const RunResult r = vtvl::sim::run_simulation(s, nullptr);
    // Ignition at 1.5 s; eta ramps at 0.5 /s; thrust = eta*62.6 kN - 6.08 kN must
    // exceed weight (about 39.4 kN) -> eta ~ 0.727 -> t ~ 2.95 s (to one tick).
    const double t_liftoff = event_time(r, "liftoff");
    EXPECT_GT(t_liftoff, 2.94);
    EXPECT_LT(t_liftoff, 2.96);
}
