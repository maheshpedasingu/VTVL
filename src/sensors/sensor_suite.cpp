#include "sensors/sensor_suite.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "core/quaternion.hpp"

namespace vtvl::sensors {
namespace {

// Stream ids: fixed per sensor so that each keeps its own sequence.
constexpr std::uint64_t kStreamImu = 1;
constexpr std::uint64_t kStreamBaro = 2;
constexpr std::uint64_t kStreamAltimeter = 3;
constexpr std::uint64_t kStreamGnss = 4;
constexpr std::uint64_t kStreamPropellant = 5;
constexpr std::uint64_t kStreamAlignment = 6;

// (I + S) M with S = diag(scale errors) and M = I + off-diagonal misalignments.
core::Mat3 error_matrix(core::Rng& rng, const ImuAxisErrors& e) {
    const double sx = rng.normal(e.scale_factor_sigma);
    const double sy = rng.normal(e.scale_factor_sigma);
    const double sz = rng.normal(e.scale_factor_sigma);
    core::Mat3 m = core::Mat3::identity();
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            if (i != j) {
                m.m[i][j] = rng.normal(e.misalignment_sigma);
            }
        }
    }
    return core::Mat3::diagonal(1.0 + sx, 1.0 + sy, 1.0 + sz) * m;
}

core::Vec3 normal_vec(core::Rng& rng, double sigma) { return {rng.normal(sigma), rng.normal(sigma), rng.normal(sigma)}; }

}  // namespace

double altimeter_true_range(const world::VehicleState& y, double x_cm_m, double mount_x_m, double z_ground_m,
                            double max_range_m, double max_beam_angle_rad) {
    const core::Vec3 axis_L = core::rotate(y.q_LB, core::Vec3{1.0, 0.0, 0.0});
    const double height = y.r_L.z + axis_L.z * (mount_x_m - x_cm_m) - z_ground_m;
    const double cos_nadir = axis_L.z;  // beam is -x_b; its angle from straight down
    if (height <= 0.0 || cos_nadir <= 0.0 || std::acos(std::min(1.0, cos_nadir)) > max_beam_angle_rad) {
        return -1.0;
    }
    const double range = height / cos_nadir;
    return (range <= max_range_m) ? range : -1.0;
}

SensorSuite::SensorSuite(const SensorParams& p, std::uint64_t seed)
    : p_(p),
      rng_imu_(seed, kStreamImu),
      rng_baro_(seed, kStreamBaro),
      rng_alt_(seed, kStreamAltimeter),
      rng_gnss_(seed, kStreamGnss),
      rng_prop_(seed, kStreamPropellant),
      rng_align_(seed, kStreamAlignment) {
    // Draw this run's fixed error parameters (order fixed: documented, testable).
    imu_err_.accel_matrix = error_matrix(rng_imu_, p_.imu.accel);
    imu_err_.gyro_matrix = error_matrix(rng_imu_, p_.imu.gyro);
    imu_err_.accel_bias = normal_vec(rng_imu_, p_.imu.accel.bias_sigma);
    imu_err_.gyro_bias = normal_vec(rng_imu_, p_.imu.gyro.bias_sigma);
    baro_bias_ = rng_baro_.normal(p_.baro.bias_sigma);
}

void SensorSuite::sample(std::int64_t tick, double t, const world::VehicleState& y, const world::ForceReport& f,
                         double z_ground_m, double usable_propellant_kg, MeasurementSink* log) {
    const auto logged = [log](const char* name, double tm, const double* v, int n, bool valid) {
        if (log == nullptr) {
            return;
        }
        MeasurementRecord r;
        r.sensor = name;
        r.t_meas_s = tm;
        for (std::size_t i = 0; i < static_cast<std::size_t>(n); ++i) {
            r.values[i] = v[i];
        }
        r.valid = valid;
        log->record(r);
    };

    // IMU: close the interval accumulated over the previous period.
    if (tick > 0 && tick % p_.imu.period_ticks == 0 && acc_ticks_ > 0) {
        const double dt = static_cast<double>(acc_ticks_) * tick_h_;
        interfaces::ImuSample s;
        s.t_meas_s = t;
        s.dt_s = dt;
        s.delta_v_B = imu_err_.accel_matrix * acc_dv_ + dt * imu_err_.accel_bias +
                      normal_vec(rng_imu_, p_.imu.accel.white_noise * std::sqrt(dt));
        s.delta_theta_B = imu_err_.gyro_matrix * acc_dtheta_ + dt * imu_err_.gyro_bias +
                          normal_vec(rng_imu_, p_.imu.gyro.white_noise * std::sqrt(dt));
        // Bias random walk, one step per sample.
        imu_err_.accel_bias += normal_vec(rng_imu_, p_.imu.accel.bias_random_walk * std::sqrt(dt));
        imu_err_.gyro_bias += normal_vec(rng_imu_, p_.imu.gyro.bias_random_walk * std::sqrt(dt));
        imu_line_.push(tick + p_.imu.delay_ticks, s);
        const double v[6] = {s.delta_v_B.x, s.delta_v_B.y, s.delta_v_B.z,
                             s.delta_theta_B.x, s.delta_theta_B.y, s.delta_theta_B.z};
        logged("imu", t, v, 6, true);
        acc_dv_ = {};
        acc_dtheta_ = {};
        acc_ticks_ = 0;
    }

    if (tick % p_.baro.period_ticks == 0) {
        interfaces::ScalarSample s;
        s.t_meas_s = t;
        s.value = f.atmosphere.pressure_pa + baro_bias_ + rng_baro_.normal(p_.baro.noise_sigma);
        s.valid = true;
        baro_line_.push(tick + p_.baro.delay_ticks, s);
        logged("baro", t, &s.value, 1, true);
    }

    if (tick % p_.altimeter.period_ticks == 0) {
        const auto& a = p_.altimeter;
        const double r = altimeter_true_range(y, f.mass.x_cm_m, a.mount_x_m, z_ground_m, a.max_range_m,
                                              a.max_beam_angle_rad);
        interfaces::ScalarSample s;
        s.t_meas_s = t;
        const double n = rng_alt_.normal();  // drawn every sample, valid or not: fixed stream position
        s.valid = r >= 0.0;
        s.value = s.valid ? r + (a.noise_sigma + a.noise_per_metre * r) * n : 0.0;
        alt_line_.push(tick + a.delay_ticks, s);
        logged("altimeter", t, &s.value, 1, s.valid);
    }

    if (tick % p_.gnss.period_ticks == 0) {
        const auto& g = p_.gnss;
        interfaces::GnssSample s;
        s.t_meas_s = t;
        s.r_L = y.r_L + core::Vec3{rng_gnss_.normal(g.horizontal_sigma_m), rng_gnss_.normal(g.horizontal_sigma_m),
                                   rng_gnss_.normal(g.vertical_sigma_m)};
        s.v_L = y.v_L + normal_vec(rng_gnss_, g.velocity_sigma_m_s);
        gnss_line_.push(tick + g.delay_ticks, s);
        const double v[6] = {s.r_L.x, s.r_L.y, s.r_L.z, s.v_L.x, s.v_L.y, s.v_L.z};
        logged("gnss", t, v, 6, true);
    }

    if (tick == 0) {
        const auto& a = p_.alignment;
        alignment_.t_meas_s = t;
        alignment_.r_L = y.r_L + normal_vec(rng_align_, a.position_sigma_m);
        alignment_.v_L = y.v_L + normal_vec(rng_align_, a.velocity_sigma_m_s);
        const core::Vec3 e{rng_align_.normal(a.heading_sigma_rad), rng_align_.normal(a.tilt_sigma_rad),
                           rng_align_.normal(a.tilt_sigma_rad)};
        alignment_.q_LB = core::normalized(y.q_LB * core::from_rotation_vector(-1.0 * e));
        alignment_pending_ = true;
        // Logged: the surveyed position and attitude (as a rotation vector), not the error.
        const core::Vec3 phi = core::to_rotation_vector(alignment_.q_LB);
        const double v[6] = {alignment_.r_L.x, alignment_.r_L.y, alignment_.r_L.z, phi.x, phi.y, phi.z};
        logged("alignment", t, v, 6, true);
    }

    if (tick % p_.propellant.period_ticks == 0) {
        interfaces::ScalarSample s;
        s.t_meas_s = t;
        s.value = usable_propellant_kg + rng_prop_.normal(p_.propellant.noise_sigma);
        s.valid = true;
        prop_line_.push(tick + p_.propellant.delay_ticks, s);
        logged("propellant", t, &s.value, 1, true);
    }

    imu_line_.release(tick);
    baro_line_.release(tick);
    alt_line_.release(tick);
    gnss_line_.release(tick);
    prop_line_.release(tick);
}

void SensorSuite::accumulate(const world::VehicleState& before, const world::VehicleState& after,
                             const core::Vec3& gravity_before_L, const core::Vec3& gravity_after_L, double h) {
    // Specific-force increment: velocity change minus the part gravity produced (M-10).
    const core::Vec3 dv_L = after.v_L - before.v_L - (0.5 * h) * (gravity_before_L + gravity_after_L);
    const core::Quaternion q_mid = core::normalized(before.q_LB + after.q_LB);
    acc_dv_ += core::inverse_rotate(q_mid, dv_L);
    acc_dtheta_ += (0.5 * h) * (before.w_B + after.w_B);
    ++acc_ticks_;
    tick_h_ = h;
}

interfaces::SensorPacket SensorSuite::packet(std::int64_t tick, double t) {
    interfaces::SensorPacket p;
    p.tick = tick;
    p.t_s = t;
    p.valid = true;
    p.from_truth = false;
    const auto take = [](auto& line, auto& out) {
        if (line.has_latest) {
            out = line.latest;
            out.fresh = line.undelivered;
            line.undelivered = false;
        }
    };
    take(imu_line_, p.imu);
    take(baro_line_, p.baro);
    take(alt_line_, p.altimeter);
    take(gnss_line_, p.gnss);
    take(prop_line_, p.propellant);
    p.propellant_kg = p.propellant.value;
    if (alignment_pending_) {
        p.alignment = alignment_;
        p.alignment.fresh = true;
        alignment_pending_ = false;
    }
    return p;
}

}  // namespace vtvl::sensors
