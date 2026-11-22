// sensor_suite.hpp - realistic sensor models (models M-10, M-11; requirements
// SEN-01 to SEN-06). Lives on the WORLD side of the flight-computer boundary:
// it reads ground truth and produces measurements, which are the only thing the
// flight software sees.
//
// IMU (M-10), sampled every `period_ticks`, delivered `delay_ticks` later:
//   true increments over the sample interval, summed over the 1 ms ticks from the
//   integrated motion itself (so they stay accurate while thrust changes fast):
//     dv_true     = sum R(q_mid)^T (v_end - v_start - (g_start + g_end) h / 2)
//                   (specific force at the CoM; q_mid = normalised mean attitude)
//     dtheta_true = sum (w_start + w_end) h / 2                (coning neglected)
//   measured:
//     dv     = (I + S_a) M_a dv_true     + b_a T + n_a,   n_a ~ N(0, VRW^2 T)
//     dtheta = (I + S_g) M_g dtheta_true + b_g T + n_g,   n_g ~ N(0, ARW^2 T)
//   S = diag(scale-factor errors), M = I + off-diagonal misalignment terms,
//   b = bias: initial value ~ N(0, sigma_b^2), then random walk b += N(0, K^2 T)
//   once per sample. All error parameters are drawn once per run from the seed.
//   On the pad, dv/dt = 0, so the accelerometer reads +g along local up.
//
// Barometer (M-11): p = p_atm(z_cm) + b_p + N(0, sigma_p^2); b_p constant per run.
// Altimeter: beam along -x_b from the mount point x_s (structural frame S).
//   Height of the mount: h = z_cm + (R x_b)_z (x_s - x_cm). The beam meets the
//   ground plane z = 0 at range r = h / cos(beam angle from nadir).
//   Valid only if 0 < r <= max_range and beam angle <= max_beam_angle.
//   Measured r + N(0, (sigma_0 + k r)^2).
// GNSS-like: r_L, v_L of the CoM + white noise (horizontal / vertical position,
//   velocity). No multipath, no correlated errors, no antenna offset.
// Propellant gauge: usable propellant + N(0, sigma^2), at the flight-software rate.
// Pad alignment (Phase 5b): at tick 0, the survey reports r + N(0, s_r^2),
//   v + N(0, s_v^2) and q_true (x) Exp(-e), e = (N(0, s_head^2), N(0, s_tilt^2),
//   N(0, s_tilt^2)) in body axes; delivered once, with the first packet.
//
// Every sensor has its own random stream (core::Rng(seed, id)), so the noise of
// one sensor does not change when another is reconfigured.
#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "core/mat3.hpp"
#include "core/random.hpp"
#include "core/vec3.hpp"
#include "interfaces/packets.hpp"
#include "world/rigid_body.hpp"

namespace vtvl::sensors {

struct ImuAxisErrors {             // one instrument (accelerometer or gyroscope)
    double white_noise{0.0};       // VRW [m/s/sqrt(s)] or ARW [rad/sqrt(s)]
    double bias_sigma{0.0};        // initial bias 1-sigma [m/s^2] or [rad/s]
    double bias_random_walk{0.0};  // [m/s^2/sqrt(s)] or [rad/s/sqrt(s)]
    double scale_factor_sigma{0.0};
    double misalignment_sigma{0.0};  // [rad]
};

struct ImuParams {
    std::int64_t period_ticks{10};
    std::int64_t delay_ticks{0};
    ImuAxisErrors accel;
    ImuAxisErrors gyro;
};

struct ScalarSensorParams {
    std::int64_t period_ticks{10};
    std::int64_t delay_ticks{0};
    double noise_sigma{0.0};
    double bias_sigma{0.0};        // barometer only
    double noise_per_metre{0.0};   // altimeter only: sigma = noise_sigma + noise_per_metre * range
    double max_range_m{0.0};       // altimeter only
    double max_beam_angle_rad{0.0};  // altimeter only
    double mount_x_m{0.0};         // altimeter only: structural frame S
};

struct GnssParams {
    std::int64_t period_ticks{200};
    std::int64_t delay_ticks{0};
    double horizontal_sigma_m{0.0};
    double vertical_sigma_m{0.0};
    double velocity_sigma_m_s{0.0};
};

struct AlignmentParams {  // pad survey that initialises the navigation filter
    double position_sigma_m{0.0};
    double velocity_sigma_m_s{0.0};
    double tilt_sigma_rad{0.0};     // about body y and z (horizontal when upright)
    double heading_sigma_rad{0.0};  // about body x (vertical when upright)
};

struct SensorParams {
    ImuParams imu;
    ScalarSensorParams baro;
    ScalarSensorParams altimeter;
    GnssParams gnss;
    ScalarSensorParams propellant;  // period = flight-software period, no delay
    AlignmentParams alignment;
};

// One logged measurement (requirement SEN-06: measurements are logged
// separately from truth and from estimates).
struct MeasurementRecord {
    std::string sensor;    // "imu", "baro", "altimeter", "gnss", "propellant"
    double t_meas_s{0.0};
    double values[6]{};    // imu: dv xyz, dtheta xyz; gnss: r xyz, v xyz; scalars: values[0]
    bool valid{true};
};

class MeasurementSink {
public:
    virtual ~MeasurementSink() = default;
    virtual void record(const MeasurementRecord& m) = 0;
};

// The realised (drawn) error parameters of one run, for tests and the log.
struct ImuRealisedErrors {
    core::Mat3 accel_matrix = core::Mat3::identity();  // (I + S) M
    core::Mat3 gyro_matrix = core::Mat3::identity();
    core::Vec3 accel_bias{};
    core::Vec3 gyro_bias{};
};

class SensorSuite {
public:
    SensorSuite(const SensorParams& p, std::uint64_t seed);

    // Called once per tick, BEFORE the flight software: forms the samples that
    // fall due at this tick from the increments accumulated over earlier ticks,
    // samples the other sensors at the current truth state, and releases
    // delayed measurements into the next packet.
    void sample(std::int64_t tick, double t, const world::VehicleState& y, const world::ForceReport& f,
                double z_ground_m, double usable_propellant_kg, MeasurementSink* log);

    // Called once per tick AFTER the physics step from `before` to `after`:
    // adds the tick's velocity and angle increments to the IMU accumulators.
    void accumulate(const world::VehicleState& before, const world::VehicleState& after,
                    const core::Vec3& gravity_before_L, const core::Vec3& gravity_after_L, double h);

    // Packet for the flight software at this tick (latest released measurement of
    // each sensor; `fresh` marks those not delivered before).
    [[nodiscard]] interfaces::SensorPacket packet(std::int64_t tick, double t);

    [[nodiscard]] const ImuRealisedErrors& imu_errors() const { return imu_err_; }
    [[nodiscard]] double baro_bias_pa() const { return baro_bias_; }

private:
    template <typename T>
    struct DelayLine {
        std::deque<std::pair<std::int64_t, T>> queue;  // (release tick, sample)
        T latest{};
        bool has_latest{false};
        bool undelivered{false};
        void push(std::int64_t release_tick, const T& s) { queue.emplace_back(release_tick, s); }
        void release(std::int64_t tick) {
            while (!queue.empty() && queue.front().first <= tick) {
                latest = queue.front().second;
                has_latest = true;
                undelivered = true;
                queue.pop_front();
            }
        }
    };

    SensorParams p_;
    core::Rng rng_imu_;
    core::Rng rng_baro_;
    core::Rng rng_alt_;
    core::Rng rng_gnss_;
    core::Rng rng_prop_;
    ImuRealisedErrors imu_err_;
    double baro_bias_{0.0};

    core::Vec3 acc_dv_{};
    core::Vec3 acc_dtheta_{};
    std::int64_t acc_ticks_{0};
    double tick_h_{0.0};

    DelayLine<interfaces::ImuSample> imu_line_;
    DelayLine<interfaces::ScalarSample> baro_line_;
    DelayLine<interfaces::ScalarSample> alt_line_;
    DelayLine<interfaces::GnssSample> gnss_line_;
    DelayLine<interfaces::ScalarSample> prop_line_;
    core::Rng rng_align_;
    interfaces::AlignmentSample alignment_;
    bool alignment_pending_{false};
};

// Altimeter geometry (also used by tests): true range along -x_b to the plane
// z = z_ground, or a negative value if the beam does not reach it within limits.
[[nodiscard]] double altimeter_true_range(const world::VehicleState& y, double x_cm_m, double mount_x_m,
                                          double z_ground_m, double max_range_m, double max_beam_angle_rad);

}  // namespace vtvl::sensors
