// Phase 6b: attitude controller and allocation (model M-13; CTL-01, CTL-03, CTL-04).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <vector>

#include "core/quaternion.hpp"
#include "fsw/attitude_control.hpp"
#include "fsw/command_validation.hpp"
#include "fsw/flight_software.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "world/rigid_body.hpp"

using vtvl::core::Quaternion;
using vtvl::core::Vec3;
using vtvl::fsw::AllocationInput;
using vtvl::fsw::AttitudeControlConfig;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
const std::filesystem::path kSource = VTVL_SOURCE_DIR;

AttitudeControlConfig config() {
    // As loaded from h1.toml (the loader is tested separately below).
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / "attitude_step_ideal.toml").vehicle.control;
}

// The moment the simulation would produce for these gimbal angles (world convention).
Vec3 world_moment(double thrust, double x_cm, double pitch, double yaw) {
    const Vec3 f = thrust * vtvl::world::nozzle_axis_B(pitch, yaw);
    return vtvl::core::cross(Vec3{-x_cm, 0.0, 0.0}, f);
}

class CollectRows : public vtvl::sim::TelemetrySink {
public:
    void row(const vtvl::sim::TelemetryRow& r) override { rows.push_back(r); }
    std::vector<vtvl::sim::TelemetryRow> rows;
};

// Attitude relative to upright, as a rotation vector in body axes.
Vec3 body_attitude(const Quaternion& q) {
    return vtvl::core::to_rotation_vector(vtvl::core::conjugate(vtvl::world::upright_attitude()) * q);
}

}  // namespace

TEST(Phase6Control, AttitudeErrorIsTheBodyRotationFromTheReference) {
    const Quaternion ref = vtvl::core::from_axis_angle(Vec3{0.3, -0.4, 0.866}, 0.7);
    const Vec3 theta{0.01, -0.02, 0.015};
    const Quaternion q = ref * vtvl::core::from_rotation_vector(theta);
    const Vec3 e = vtvl::fsw::attitude_error(ref, q);
    EXPECT_NEAR(e.x, theta.x, 1e-15);
    EXPECT_NEAR(e.y, theta.y, 1e-15);
    EXPECT_NEAR(e.z, theta.z, 1e-15);
    // Sign of the quaternion does not matter (double cover).
    const Vec3 e2 = vtvl::fsw::attitude_error(ref, -q);
    EXPECT_NEAR(e2.y, theta.y, 1e-15);
}

TEST(Phase6Control, AllocationReproducesTheCommandedMomentInTheWorldConvention) {
    AttitudeControlConfig c = config();
    c.gimbal_step_per_cycle_rad = 1.0;  // no rate limit for this test
    AllocationInput in;
    in.thrust_n = 50000.0;
    in.x_cm_m = 3.5;
    in.moment_cmd_B = {0.0, 6000.0, -9000.0};
    const auto out = vtvl::fsw::allocate(in, c);
    EXPECT_NEAR(out.magnitude_scale, 1.0, 0.0);
    const Vec3 m = world_moment(in.thrust_n, in.x_cm_m, out.gimbal_pitch_rad, out.gimbal_yaw_rad);
    EXPECT_NEAR(m.y, 6000.0, 1e-8);
    EXPECT_NEAR(m.z, -9000.0, 1e-8);
}

TEST(Phase6Control, SaturationKeepsTheMomentDirection) {
    AttitudeControlConfig c = config();
    c.gimbal_step_per_cycle_rad = 1.0;
    AllocationInput in;
    in.thrust_n = 20000.0;
    in.x_cm_m = 3.5;
    in.moment_cmd_B = {0.0, 30000.0, 15000.0};  // far beyond the 6 deg limit
    const auto out = vtvl::fsw::allocate(in, c);
    EXPECT_LT(out.magnitude_scale, 0.5);
    EXPECT_LE(std::abs(out.gimbal_pitch_rad), c.gimbal_limit_rad);
    EXPECT_LE(std::abs(out.gimbal_yaw_rad), c.gimbal_limit_rad);
    EXPECT_NEAR(std::abs(out.gimbal_pitch_rad), c.gimbal_limit_rad, 1e-15);  // the larger axis is at the limit
    const Vec3 m = world_moment(in.thrust_n, in.x_cm_m, out.gimbal_pitch_rad, out.gimbal_yaw_rad);
    EXPECT_NEAR(m.z / m.y, 0.5, 1e-12);  // same direction as commanded
}

TEST(Phase6Control, RateLimitKeepsTheStepDirectionAndPassesValidation) {
    const AttitudeControlConfig c = config();
    AllocationInput in;
    in.thrust_n = 50000.0;
    in.x_cm_m = 3.5;
    in.moment_cmd_B = {0.0, -12000.0, 4000.0};
    in.last_gimbal_pitch_rad = 0.002;  // reachable from 0 in one cycle (validator starts at 0)
    in.last_gimbal_yaw_rad = -0.001;
    const auto out = vtvl::fsw::allocate(in, c);
    EXPECT_LT(out.rate_scale, 1.0);
    const double sp = out.gimbal_pitch_rad - in.last_gimbal_pitch_rad;
    const double sy = out.gimbal_yaw_rad - in.last_gimbal_yaw_rad;
    EXPECT_NEAR(std::max(std::abs(sp), std::abs(sy)), c.gimbal_step_per_cycle_rad, 1e-15);
    // Direction of the step = direction toward the unlimited target.
    AttitudeControlConfig free = c;
    free.gimbal_step_per_cycle_rad = 1.0;
    const auto target = vtvl::fsw::allocate(in, free);
    EXPECT_NEAR(sy / sp, (target.gimbal_yaw_rad - in.last_gimbal_yaw_rad) /
                             (target.gimbal_pitch_rad - in.last_gimbal_pitch_rad), 1e-9);
    vtvl::fsw::CommandValidator v({0.4, 1.0, c.gimbal_limit_rad, c.gimbal_step_per_cycle_rad / c.period_s *
                                                                    (1.0 + 1e-9), c.period_s});
    vtvl::interfaces::ActuatorCommand cmd;
    cmd.throttle = 1.0;
    cmd.gimbal_pitch_rad = in.last_gimbal_pitch_rad;
    cmd.gimbal_yaw_rad = in.last_gimbal_yaw_rad;
    EXPECT_FALSE(v.validate(cmd).rejected);
    cmd.gimbal_pitch_rad = out.gimbal_pitch_rad;
    cmd.gimbal_yaw_rad = out.gimbal_yaw_rad;
    EXPECT_FALSE(v.validate(cmd).rejected);
}

TEST(Phase6Control, RcsPulseWidthDeadBandAndSaturation) {
    const AttitudeControlConfig c = config();  // 60 N m full-on, 5 ms minimum, 10 ms cycle
    AllocationInput in;
    in.moment_cmd_B = {45.0, 0.0, 0.0};
    EXPECT_NEAR(vtvl::fsw::allocate(in, c).rcs_roll_on_time_s, 0.0075, 1e-15);
    in.moment_cmd_B = {-29.0, 0.0, 0.0};  // 4.83 ms < 5 ms: dead band
    EXPECT_NEAR(vtvl::fsw::allocate(in, c).rcs_roll_on_time_s, 0.0, 0.0);
    in.moment_cmd_B = {-500.0, 0.0, 0.0};
    const auto sat = vtvl::fsw::allocate(in, c);
    EXPECT_NEAR(sat.rcs_roll_on_time_s, -0.01, 1e-15);
    EXPECT_TRUE(sat.roll_saturated);
}

TEST(Phase6Control, NoThrustOrEngineOffCentresTheGimbal) {
    vtvl::fsw::AttitudeController ctl(config());
    vtvl::fsw::AttitudeSetpoint sp;
    sp.engaged = true;
    sp.throttle = 1.0;
    sp.thrust_expected = true;
    sp.q_LB_ref = vtvl::fsw::fsw_upright_attitude();
    vtvl::fsw::AttitudeEstimate est;
    est.q_LB = sp.q_LB_ref * vtvl::core::from_axis_angle(Vec3{0, 1, 0}, 0.02);
    est.specific_force_x_m_s2 = 15.0;
    est.usable_propellant_kg = 2000.0;
    for (int i = 0; i < 20; ++i) {
        (void)ctl.step(sp, est);
    }
    EXPECT_GT(std::abs(ctl.telemetry().allocation.gimbal_pitch_rad), 0.01);
    // Engine commanded off: drag-like specific force is not thrust; gimbal ramps to zero.
    sp.throttle = 0.0;
    sp.thrust_expected = false;  // past the tail-off (Phase 7b)
    est.specific_force_x_m_s2 = 5.0;
    double g = 1.0;
    for (int i = 0; i < 60; ++i) {
        g = ctl.step(sp, est).gimbal_pitch_rad;
    }
    EXPECT_NEAR(g, 0.0, 0.0);
}

TEST(Phase6Control, VehicleTableInterpolatesAndClamps) {
    const auto c = config();
    const auto lo = c.table.at(-50.0);
    const auto mid = c.table.at(300.0);  // halfway between 200 and 400
    EXPECT_NEAR(lo.mass_kg, 1620.0, 0.0);
    EXPECT_NEAR(mid.mass_kg, 1920.0, 1e-9);
    EXPECT_NEAR(mid.x_cm_m, 0.5 * (4.0478 + 3.8659), 1e-12);
    EXPECT_NEAR(c.table.at(1e6).j_transverse_kg_m2, 21499.4, 1e-9);
}

// FSW-01: in realistic mode the controller must not read the packet's truth fields.
TEST(Phase6Control, RealisticModeIgnoresTruthFieldsInThePacket) {
    const auto sc = vtvl::sim::load_scenario(kSource / "config" / "scenarios" / "attitude_step_realistic.toml");
    vtvl::fsw::FlightSoftware a(sc.program, sc.vehicle.navigation, sc.fsw_options());
    vtvl::fsw::FlightSoftware b(sc.program, sc.vehicle.navigation, sc.fsw_options());
    vtvl::interfaces::SensorPacket p;
    p.valid = true;
    p.alignment.fresh = true;
    p.alignment.q_LB = vtvl::fsw::fsw_upright_attitude();
    p.propellant_kg = 2400.0;
    p.propellant.value = 2400.0;
    p.propellant.valid = p.propellant.fresh = true;
    for (int k = 0; k < 300; ++k) {
        p.tick = 10 * k;
        p.t_s = 0.01 * k;
        p.imu = {p.t_s, 0.01, Vec3{0.15, 0.0, 0.0}, Vec3{0.0, 1e-5, 0.0}, true};
        vtvl::interfaces::SensorPacket poisoned = p;
        poisoned.q_LB = vtvl::core::from_axis_angle(Vec3{1, 0, 0}, 1.0);
        poisoned.w_B = {5.0, -5.0, 5.0};
        poisoned.specific_force_B = {-100.0, 50.0, 50.0};
        const auto oa = a.step(p);
        const auto ob = b.step(poisoned);
        EXPECT_NEAR(oa.command.gimbal_pitch_rad, ob.command.gimbal_pitch_rad, 0.0);
        EXPECT_NEAR(oa.command.gimbal_yaw_rad, ob.command.gimbal_yaw_rad, 0.0);
        EXPECT_NEAR(oa.command.rcs_roll_on_time_s, ob.command.rcs_roll_on_time_s, 0.0);
    }
}

TEST(Phase6Control, ShippedClosedLoopScenariosLoad) {
    for (const char* name : {"attitude_step_ideal.toml", "attitude_step_realistic.toml"}) {
        const auto sc = vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
        EXPECT_TRUE(sc.program_type == vtvl::fsw::ProgramType::AttitudeHoldHop);
        EXPECT_NEAR(sc.attitude_step.angle_rad, 2.0 * kDeg, 1e-15);
        EXPECT_NEAR(sc.vehicle.control.period_s, 0.01, 1e-15);
        EXPECT_NEAR(sc.vehicle.control.rcs_roll_moment_n_m, 60.0, 1e-12);
    }
}

// Closed loop on the ideal sensor: the vehicle follows a 2 deg pitch step and comes back.
TEST(Phase6Control, ClosedLoopPitchStepIsFollowedAndUndone) {
    const auto sc = vtvl::sim::load_scenario(kSource / "config" / "scenarios" / "attitude_step_ideal.toml");
    CollectRows rows;
    const auto res = vtvl::sim::run_simulation(sc, &rows);
    EXPECT_TRUE(res.rejected_commands == 0);
    double peak = 0.0;
    for (const auto& r : rows.rows) {
        const Vec3 a = body_attitude(r.state.q_LB);
        if (r.t_s >= 6.0 && r.t_s < 10.0) {
            peak = std::max(peak, a.y);
        }
        if (r.t_s >= 8.0 && r.t_s < 10.0) {
            EXPECT_NEAR(a.y, 2.0 * kDeg, 0.03 * kDeg);  // settled on the step
        }
        if (r.t_s >= 12.0 && r.t_s < 19.0) {
            EXPECT_LT(std::abs(a.y), 0.1 * kDeg);  // back upright (small aero trim error)
            EXPECT_LT(std::abs(a.z), 1e-6);
        }
    }
    EXPECT_GT(peak, 2.0 * kDeg);
    EXPECT_LT(peak, 2.2 * kDeg);  // overshoot under 10 % (zeta = 0.7 with lag and delay: ~5 %)
}
