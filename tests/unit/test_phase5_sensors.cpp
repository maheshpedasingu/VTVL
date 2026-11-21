// Phase 5a: random numbers and sensor models (M-10, M-11; SEN-01 to SEN-06).
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "core/frames.hpp"
#include "core/random.hpp"
#include "sensors/sensor_suite.hpp"
#include "sim/executive.hpp"
#include "sim/toml_subset.hpp"
#include "unit/test_sim_support.hpp"

using vtvl::sensors::SensorParams;
using vtvl::sensors::SensorSuite;
using vtvl::sim::Scenario;

namespace {

// Sensor parameters with every error source OFF: outputs must equal truth.
SensorParams perfect_sensors() {
    SensorParams p;
    p.imu.period_ticks = 10;
    p.baro.period_ticks = 50;
    p.altimeter.period_ticks = 50;
    p.altimeter.max_range_m = 150.0;
    p.altimeter.max_beam_angle_rad = 30.0 * std::numbers::pi / 180.0;
    p.altimeter.mount_x_m = -1.0;
    p.gnss.period_ticks = 200;
    p.propellant.period_ticks = 10;
    return p;
}

struct Rig {
    Scenario s = vtvl::test::h1_scenario();
    vtvl::world::DynamicsContext ctx;
    Rig() {
        ctx.gravity = &s.gravity;
        ctx.atmosphere = &s.atmosphere;
        ctx.aero = &s.vehicle.aero;
        ctx.engine = &s.vehicle.engine;
        ctx.mass_model = &s.vehicle.mass_model;
        ctx.dry_mass_kg = s.vehicle.dry_mass_kg;
        ctx.on_pad = true;
        s.atmosphere.model = vtvl::world::AtmosphereModel::Ussa1976;
    }
    // Runs `ticks` ticks with the vehicle held at state y; returns the packets seen
    // at flight-software cycles (every 10 ticks).
    std::vector<vtvl::interfaces::SensorPacket> hold(SensorSuite& suite, const vtvl::world::VehicleState& y,
                                                     int ticks, vtvl::sensors::MeasurementSink* log = nullptr) {
        std::vector<vtvl::interfaces::SensorPacket> out;
        const auto f = vtvl::world::evaluate_forces(y, ctx);
        const auto d = vtvl::world::vehicle_derivative(y, ctx);
        const auto g = vtvl::world::gravity_L(s.gravity, y.r_L);
        for (int k = 0; k <= ticks; ++k) {
            const double t = k * 1e-3;
            suite.sample(k, t, y, f, 0.0, 1234.0, log);
            if (k % 10 == 0) {
                out.push_back(suite.packet(k, t));
            }
            suite.accumulate(y, d, g, 1e-3);
        }
        return out;
    }
};

class Collect : public vtvl::sensors::MeasurementSink {
public:
    void record(const vtvl::sensors::MeasurementRecord& m) override { all.push_back(m); }
    std::vector<vtvl::sensors::MeasurementRecord> all;
};

}  // namespace

// ---- Random numbers -----------------------------------------------------------
TEST(Random, SameSeedAndStreamRepeatDifferentStreamsDiffer) {
    vtvl::core::Rng a(42, 1);
    vtvl::core::Rng b(42, 1);
    vtvl::core::Rng c(42, 2);
    bool all_equal = true;
    bool any_equal_c = false;
    for (int i = 0; i < 1000; ++i) {
        const auto x = a.next_u64();
        all_equal = all_equal && (x == b.next_u64());
        any_equal_c = any_equal_c || (x == c.next_u64());
    }
    EXPECT_TRUE(all_equal);
    EXPECT_FALSE(any_equal_c);
}

TEST(Random, NormalHasZeroMeanAndUnitVariance) {
    vtvl::core::Rng r(7, 3);
    const int n = 400000;
    double sum = 0.0;
    double sum2 = 0.0;
    double sum4 = 0.0;
    for (int i = 0; i < n; ++i) {
        const double x = r.normal();
        sum += x;
        sum2 += x * x;
        sum4 += x * x * x * x;
    }
    const double mean = sum / n;
    const double var = sum2 / n - mean * mean;
    // Standard errors: mean 1/sqrt(n) = 0.0016; variance sqrt(2/n) = 0.0022.
    EXPECT_NEAR(mean, 0.0, 0.0064);
    EXPECT_NEAR(var, 1.0, 0.009);
    EXPECT_NEAR(sum4 / n, 3.0, 0.05);  // Gaussian kurtosis
}

TEST(Random, UniformIsInUnitInterval) {
    vtvl::core::Rng r(1, 1);
    for (int i = 0; i < 100000; ++i) {
        const double u = r.uniform();
        EXPECT_TRUE(u >= 0.0 && u < 1.0);
    }
}

// ---- IMU (M-10) -----------------------------------------------------------------
TEST(SensorImu, PerfectImuOnThePadReadsPlusGAlongTheAxis) {
    Rig rig;
    SensorSuite suite(perfect_sensors(), 1);
    const auto packets = rig.hold(suite, rig.s.initial, 100);
    const auto& imu = packets.back().imu;
    EXPECT_NEAR(imu.dt_s, 0.01, 1e-15);
    const double g = vtvl::core::kStandardGravity * std::pow(6356766.0 / (6356766.0 + 0.0), 2);
    EXPECT_NEAR(imu.delta_v_B.x, g * 0.01, 1e-15);  // specific force +g up = +x_b when upright
    EXPECT_NEAR(imu.delta_v_B.y, 0.0, 1e-15);
    EXPECT_NEAR(imu.delta_v_B.z, 0.0, 1e-15);
    EXPECT_NEAR(vtvl::core::norm(imu.delta_theta_B), 0.0, 0.0);
}

TEST(SensorImu, ScaleFactorMisalignmentAndBiasAreAppliedAsSpecified) {
    Rig rig;
    SensorParams p = perfect_sensors();
    p.imu.accel.scale_factor_sigma = 1e-3;
    p.imu.accel.misalignment_sigma = 1e-3;
    p.imu.accel.bias_sigma = 0.05;
    p.imu.gyro.bias_sigma = 1e-3;
    SensorSuite suite(p, 99);
    const auto e = suite.imu_errors();  // drawn at construction, constant (no random walk)
    vtvl::world::VehicleState y = rig.s.initial;
    y.w_B = {0.1, -0.2, 0.3};  // held fixed: only the gyro input matters here
    const auto packets = rig.hold(suite, y, 30);
    const auto& imu = packets.back().imu;
    const double g = vtvl::core::kStandardGravity;
    const vtvl::core::Vec3 dv_expect = e.accel_matrix * vtvl::core::Vec3{g * 0.01, 0.0, 0.0} + 0.01 * e.accel_bias;
    const vtvl::core::Vec3 dth_expect = e.gyro_matrix * (0.01 * y.w_B) + 0.01 * e.gyro_bias;
    EXPECT_NEAR(vtvl::core::norm(imu.delta_v_B - dv_expect), 0.0, 1e-15);
    EXPECT_NEAR(vtvl::core::norm(imu.delta_theta_B - dth_expect), 0.0, 1e-17);
    EXPECT_GT(vtvl::core::norm(e.accel_bias), 0.0);  // errors were really drawn
    EXPECT_GT(std::abs(e.accel_matrix.m[0][1]), 0.0);
}

TEST(SensorImu, DelayedSampleArrivesInTheNextCycle) {
    Rig rig;
    SensorParams p = perfect_sensors();
    p.imu.delay_ticks = 2;
    SensorSuite suite(p, 1);
    const auto packets = rig.hold(suite, rig.s.initial, 30);
    // Sample measured at t = 0.01 s is released at tick 12, so the packet at tick 10
    // still has nothing and the packet at tick 20 carries it.
    EXPECT_FALSE(packets[1].imu.fresh);
    EXPECT_TRUE(packets[2].imu.fresh);
    EXPECT_NEAR(packets[2].imu.t_meas_s, 0.01, 1e-15);
    EXPECT_NEAR(packets[3].imu.t_meas_s, 0.02, 1e-15);
}

// ---- Barometer, altimeter, GNSS (M-11) -------------------------------------------
TEST(SensorBaro, PressureEqualsAtmospherePlusTheDrawnBias) {
    Rig rig;
    SensorParams p = perfect_sensors();
    p.baro.bias_sigma = 20.0;
    SensorSuite suite(p, 5);
    vtvl::world::VehicleState y = rig.s.initial;
    y.r_L.z = 500.0;
    const auto packets = rig.hold(suite, y, 60);
    const double p_true = vtvl::world::ussa1976_state(500.0, 6356766.0).pressure_pa;
    EXPECT_NEAR(packets.back().baro.value, p_true + suite.baro_bias_pa(), 1e-9);
    EXPECT_GT(std::abs(suite.baro_bias_pa()), 0.0);
}

TEST(SensorAltimeter, RangeFollowsTiltAndLimits) {
    Rig rig;
    const auto mp = vtvl::world::mass_properties(rig.s.vehicle.mass_model, 2500.0);
    vtvl::world::VehicleState y = rig.s.initial;
    y.r_L.z = 50.0;
    const double below = mp.x_cm_m + 1.0;  // mount is 1 m below the pivot, pivot x_cm below the CoM
    const double lim = 30.0 * std::numbers::pi / 180.0;
    EXPECT_NEAR(vtvl::sensors::altimeter_true_range(y, mp.x_cm_m, -1.0, 0.0, 150.0, lim), 50.0 - below, 1e-12);
    const double a = 20.0 * std::numbers::pi / 180.0;  // tilt 20 deg about y_L
    y.q_LB = vtvl::core::from_axis_angle(vtvl::core::kYHat, a) * vtvl::world::upright_attitude();
    const double h = 50.0 - below * std::cos(a);
    EXPECT_NEAR(vtvl::sensors::altimeter_true_range(y, mp.x_cm_m, -1.0, 0.0, 150.0, lim), h / std::cos(a), 1e-12);
    y.q_LB = vtvl::core::from_axis_angle(vtvl::core::kYHat, 0.6) * vtvl::world::upright_attitude();  // 34 deg
    EXPECT_LT(vtvl::sensors::altimeter_true_range(y, mp.x_cm_m, -1.0, 0.0, 150.0, lim), 0.0);
    y.q_LB = vtvl::world::upright_attitude();
    y.r_L.z = 400.0;
    EXPECT_LT(vtvl::sensors::altimeter_true_range(y, mp.x_cm_m, -1.0, 0.0, 150.0, lim), 0.0);  // beyond range
}

TEST(SensorGnss, NoiseStatisticsMatchTheConfiguredSigmas) {
    // M-11 validation: statistics of measurement minus truth.
    Rig rig;
    SensorParams p = perfect_sensors();
    p.gnss.horizontal_sigma_m = 1.5;
    p.gnss.vertical_sigma_m = 3.0;
    p.gnss.velocity_sigma_m_s = 0.1;
    SensorSuite suite(p, 11);
    vtvl::world::VehicleState y = rig.s.initial;
    y.r_L = {10.0, 20.0, 300.0};
    Collect log;
    (void)rig.hold(suite, y, 200 * 20000, &log);
    double sx = 0.0, sz = 0.0, sv = 0.0, mx = 0.0;
    int n = 0;
    for (const auto& m : log.all) {
        if (m.sensor != "gnss") {
            continue;
        }
        const double ex = m.values[0] - 10.0;
        mx += ex;
        sx += ex * ex;
        sz += (m.values[2] - 300.0) * (m.values[2] - 300.0);
        sv += m.values[4] * m.values[4];
        ++n;
    }
    ASSERT_GT(n, 19000);
    // Relative standard error of a sigma estimate from n samples: 1/sqrt(2n) = 0.5 %.
    EXPECT_NEAR(std::sqrt(sx / n) / 1.5, 1.0, 0.03);
    EXPECT_NEAR(std::sqrt(sz / n) / 3.0, 1.0, 0.03);
    EXPECT_NEAR(std::sqrt(sv / n) / 0.1, 1.0, 0.03);
    EXPECT_NEAR(mx / n, 0.0, 4.0 * 1.5 / std::sqrt(n));
}

TEST(SensorGnss, ArrivesAtItsRateWithFreshFlags) {
    Rig rig;
    SensorSuite suite(perfect_sensors(), 1);
    const auto packets = rig.hold(suite, rig.s.initial, 1000);
    int fresh = 0;
    for (const auto& p : packets) {
        fresh += p.gnss.fresh ? 1 : 0;
    }
    EXPECT_NEAR(fresh, 6, 0);  // t = 0, 0.2, 0.4, 0.6, 0.8, 1.0 s
}

// ---- Whole runs ------------------------------------------------------------------
namespace {
Scenario realistic_hop() {
    Scenario s = vtvl::test::h1_scenario();
    s.atmosphere.model = vtvl::world::AtmosphereModel::Ussa1976;
    s.engine_dynamics = vtvl::world::EngineDynamics::FirstOrder;
    s.sensor_mode = vtvl::sim::SensorMode::Realistic;
    s.truth_access = false;
    s.vehicle.sensors = perfect_sensors();
    s.vehicle.sensors.imu.accel.white_noise = 8.3e-4;
    s.vehicle.sensors.gnss.horizontal_sigma_m = 1.5;
    s.vehicle.sensors.propellant.noise_sigma = 5.0;
    s.seed = 3;
    return s;
}
}  // namespace

TEST(Phase5, OpenLoopTruthIsUnchangedByRealisticSensors) {
    // The open-loop program uses only time and the propellant gauge, so the truth
    // trajectory must be bit-identical with ideal or realistic sensors.
    Scenario ideal = realistic_hop();
    ideal.sensor_mode = vtvl::sim::SensorMode::Ideal;
    ideal.truth_access = true;
    const auto a = vtvl::sim::run_simulation(ideal, nullptr);
    const auto b = vtvl::sim::run_simulation(realistic_hop(), nullptr);
    EXPECT_NEAR(a.t_end_s, b.t_end_s, 0.0);
    EXPECT_NEAR(a.final_state.v_L.z, b.final_state.v_L.z, 0.0);
    EXPECT_NEAR(a.apogee_m, b.apogee_m, 0.0);
}

TEST(Phase5, MeasurementsAreDeterministicForASeedAndChangeWithIt) {
    Collect a, b, c;
    (void)vtvl::sim::run_simulation(realistic_hop(), nullptr, &a);
    (void)vtvl::sim::run_simulation(realistic_hop(), nullptr, &b);
    Scenario other = realistic_hop();
    other.seed = 4;
    (void)vtvl::sim::run_simulation(other, nullptr, &c);
    ASSERT_EQ(a.all.size(), b.all.size());
    bool same = true;
    bool differs = false;
    for (std::size_t i = 0; i < a.all.size(); ++i) {
        for (int k = 0; k < 6; ++k) {
            same = same && a.all[i].values[k] == b.all[i].values[k];
            differs = differs || a.all[i].values[k] != c.all[i].values[k];
        }
    }
    EXPECT_TRUE(same);
    EXPECT_TRUE(differs);
}

TEST(Phase5, TruthAccessFlagMustMatchTheSensorMode) {
    Scenario s = realistic_hop();
    s.truth_access = true;  // realistic sensors with truth access: not allowed
    bool threw = false;
    try {
        (void)vtvl::sim::run_simulation(s, nullptr);
    } catch (const vtvl::sim::ConfigError&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}
