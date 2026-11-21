// Phase 2 verification cases (V&V Plan): V-01, V-02, V-03, V-12, V-13, plus
// the pad constraint, event logging and the truth-access rule (FSW-02).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "core/constants.hpp"
#include "sim/executive.hpp"
#include "sim/telemetry.hpp"
#include "sim/toml_subset.hpp"
#include "unit/test_sim_support.hpp"

using vtvl::sim::RunResult;
using vtvl::sim::Scenario;
using vtvl::sim::TelemetryRow;

namespace {

constexpr double kG0 = vtvl::core::kStandardGravity;

class CollectRows : public vtvl::sim::TelemetrySink {
public:
    void row(const TelemetryRow& r) override { rows.push_back(r); }
    std::vector<TelemetryRow> rows;
};

bool has_event(const RunResult& r, const std::string& name, double t, double tol) {
    for (const auto& e : r.events) {
        if (e.name == name && std::abs(e.t_s - t) <= tol) {
            return true;
        }
    }
    return false;
}

}  // namespace

// ---- V-01: vacuum free fall, constant g --------------------------------------
// Exact: z(t) = z0 - g t^2 / 2. RK4 integrates a quadratic exactly, so only
// round-off remains. Criterion: position error < 1e-9 m; contact time error < 1e-8 s.
TEST(VerificationV01, FreeFallMatchesExactSolution) {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::Constant;
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 1000.0};
    s.program.ignition_time_s = 1.0e6;  // never ignites
    s.telemetry_period_ticks = 1;
    CollectRows rows;
    const RunResult r = vtvl::sim::run_simulation(s, &rows);

    double worst = 0.0;
    for (const auto& row : rows.rows) {
        if (row.final_row) {
            continue;
        }
        const double exact = 1000.0 - 0.5 * kG0 * row.t_s * row.t_s;
        worst = std::max(worst, std::abs(row.state.r_L.z - exact));
    }
    EXPECT_LT(worst, 1e-9) << "max |z - exact| = " << worst << " m";
    EXPECT_NEAR(r.t_end_s, std::sqrt(2.0 * 1000.0 / kG0), 1e-8);
    EXPECT_TRUE(r.termination == "ground_contact");
}

// ---- V-02: constant force in 3D (projectile) ---------------------------------
TEST(VerificationV02, ProjectileMatchesExactSolutionOnAllAxes) {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::Constant;
    s.initial_on_pad = false;
    s.initial.r_L = {10.0, -20.0, 500.0};
    s.initial.v_L = {30.0, -15.0, 40.0};
    s.program.ignition_time_s = 1.0e6;
    s.telemetry_period_ticks = 1;
    CollectRows rows;
    (void)vtvl::sim::run_simulation(s, &rows);

    double worst = 0.0;
    for (const auto& row : rows.rows) {
        const double t = row.t_s;
        const vtvl::core::Vec3 exact{10.0 + 30.0 * t, -20.0 - 15.0 * t, 500.0 + 40.0 * t - 0.5 * kG0 * t * t};
        const vtvl::core::Vec3 d = row.state.r_L - exact;
        worst = std::max({worst, std::abs(d.x), std::abs(d.y), std::abs(d.z)});
    }
    EXPECT_LT(worst, 1e-9) << "max position error = " << worst << " m";
}

// ---- V-03: thrust in vacuum, zero gravity, burn to depletion -----------------
// Exact: delta-v = c ln(m0 / m1) (Tsiolkovsky), flameout at usable / mdot.
TEST(VerificationV03, TsiolkovskyAndMassConservation) {
    Scenario s = vtvl::test::h1_scenario();
    s.gravity.model = vtvl::world::GravityModel::None;
    s.initial_on_pad = false;
    s.initial.r_L = {0.0, 0.0, 1000.0};
    s.program = {0.0, 1.0e6, 1.0, {0.0, 0.0, 1.0}};
    s.fsw_period_ticks = 1;
    s.max_time_s = 120.0;
    const RunResult r = vtvl::sim::run_simulation(s, nullptr);

    const double c = 290.0 * kG0;
    const double m0 = s.initial.m_kg;
    const double m_empty = s.vehicle.dry_mass_kg + s.vehicle.propellant_residual_kg;
    const double dv_exact = c * std::log(m0 / m_empty);
    EXPECT_NEAR(r.final_state.v_L.z / dv_exact, 1.0, 1e-6) << "dv = " << r.final_state.v_L.z << " vs " << dv_exact;
    EXPECT_NEAR(r.final_state.m_kg, m_empty, 1e-9 * m_empty);
    EXPECT_TRUE(has_event(r, "flameout", 2400.0 / 22.0, 1e-8)) << "flameout not at usable / mdot";
}

// ---- V-12: step-size convergence ---------------------------------------------
// Powered ascent, inverse-square gravity, altitude after 40 s. Errors against a
// 1 ms reference for steps 2, 1, 0.5 s must fall by ~2^4 = 16 per halving.
TEST(VerificationV12, Rk4ObservedOrderIsFour) {
    const auto z_at_40s = [](std::int64_t tick_us) {
        Scenario s = vtvl::test::h1_scenario();
        s.tick_us = tick_us;
        s.fsw_period_ticks = 1;
        s.max_time_s = 40.0;
        s.initial_on_pad = false;
        s.initial.r_L = {0.0, 0.0, 100.0};
        s.program = {0.0, 1.0e6, 1.0, {0.0, 0.0, 1.0}};
        return vtvl::sim::run_simulation(s, nullptr).final_state.r_L.z;
    };
    const double ref = z_at_40s(1000);
    const double e1 = std::abs(z_at_40s(2000000) - ref);
    const double e2 = std::abs(z_at_40s(1000000) - ref);
    const double e3 = std::abs(z_at_40s(500000) - ref);
    const double p1 = std::log2(e1 / e2);
    const double p2 = std::log2(e2 / e3);
    EXPECT_GT(p1, 3.7) << "errors " << e1 << ", " << e2 << ", " << e3;
    EXPECT_LT(p1, 4.3);
    EXPECT_GT(p2, 3.7);
    EXPECT_LT(p2, 4.3);
}

// ---- V-13: determinism -------------------------------------------------------
TEST(VerificationV13, TwoRunsProduceIdenticalTelemetry) {
    const Scenario s = vtvl::test::h1_scenario();
    const auto run_to_text = [&s]() {
        std::ostringstream csv;
        std::ostringstream json;
        vtvl::sim::CsvTelemetry sink(csv);
        const RunResult r = vtvl::sim::run_simulation(s, &sink);
        vtvl::sim::write_run_json(json, s, r);
        return csv.str() + json.str();
    };
    const std::string a = run_to_text();
    const std::string b = run_to_text();
    EXPECT_GT(a.size(), 1000u);
    EXPECT_TRUE(a == b) << "telemetry differs between identical runs";
}

// ---- Pad constraint, events, truth-access rule -------------------------------
TEST(Phase2, VehicleStaysOnPadUntilIgnitionThenLiftsOff) {
    const Scenario s = vtvl::test::h1_scenario();  // ignition at 1.0 s, T/W ~ 1.59 in vacuum
    CollectRows rows;
    const RunResult r = vtvl::sim::run_simulation(s, &rows);
    for (const auto& row : rows.rows) {
        if (row.t_s < 1.0) {
            EXPECT_NEAR(row.state.r_L.z, 0.0, 0.0);
            EXPECT_NEAR(row.state.m_kg, s.initial.m_kg, 0.0);
        }
    }
    EXPECT_TRUE(has_event(r, "liftoff", 1.0, 0.0));
    EXPECT_TRUE(has_event(r, "ignition_command", 1.0, 0.0));
    EXPECT_TRUE(has_event(r, "cutoff_command", 19.0, 0.0));
    EXPECT_GT(r.apogee_m, 1000.0);
}

TEST(Phase2, MassAfterTimedBurnEqualsMassFlowTimesTime) {
    const Scenario s = vtvl::test::h1_scenario();
    CollectRows rows;
    (void)vtvl::sim::run_simulation(s, &rows);
    const double expected = s.initial.m_kg - 22.0 * 18.0;  // 18 s at full throttle
    EXPECT_NEAR(rows.rows.back().state.m_kg, expected, 1e-8);
}

TEST(Phase2, RefusesToRunWithoutTruthAccessFlag) {
    Scenario s = vtvl::test::h1_scenario();
    s.truth_access = false;
    bool threw = false;
    try {
        (void)vtvl::sim::run_simulation(s, nullptr);
    } catch (const vtvl::sim::ConfigError&) {
        threw = true;
    }
    EXPECT_TRUE(threw) << "FSW-02: running on ideal sensors must require truth_access = true";
}

TEST(Phase2, ClockHasNoAccumulatedDrift) {
    const vtvl::sim::Clock c(1000);
    // Summing 0.001 a million times drifts; the integer clock does not.
    EXPECT_NEAR(c.time(1000000), 1000.0, 0.0);
    EXPECT_NEAR(c.time(123456789), 123456.789, 0.0);
}
