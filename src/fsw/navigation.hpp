// navigation.hpp - error-state extended Kalman filter (model M-12; NAV-01..03).
//
// Formulation: Sola, "Quaternion kinematics for the error-state Kalman filter"
// (2017, arXiv:1711.02508), with the attitude error in BODY axes:
//   q_true = q_hat (x) Exp(dtheta).
//
// Nominal state: r_L, v_L, q_LB, accelerometer bias b_a, gyro bias b_g (body),
// barometer bias b_p, axial coupling k_a. Error state (19): dr, dv, dtheta, db_a,
// db_g, db_p, dk_a. The baseline plan had 15 states; the barometer bias (1-sigma
// about 1.7 m of altitude) was added because leaving it out makes the filter
// overconfident in altitude (P5-08); k_a was added in Phase 6b (P6-06) because
// the accelerometer scale factor and misalignment act, on this vehicle, as an
// error proportional to the AXIAL specific force:
//   f_meas = f + b_a + k_a f_x,   k_a = (s_x, m_yx, m_zx)
// which looks like a bias while thrust is steady and becomes wrong when it
// changes (the overconfidence found in Phase 5b, P5-10).
//
// Propagation, per IMU sample (dv, dtheta over T):
//   w = dtheta/T - b_g,  f = dv/T - b_a - k_a (dv_x/T)
//   q <- q (x) Exp(w T);  a = 1/2 (R0 + R1) f + g(z);  r <- r + v T + a T^2/2;  v <- v + a T
//   F = I + A T with  dr/dv = I,  dv/dtheta = -R0 [f]x,  dv/db_a = -R0,  dv/dk_a = -f_x R0,
//                     dtheta/dtheta = Exp(w T)^T (exact),  dtheta/db_g = -I
//   Q = diag(0, VRW^2 T, ARW^2 T, K_a^2 T, K_g^2 T, 0, 0)
//   (gravity gradient and the CoM-to-IMU lever arm are neglected.)
//
// Updates (gated by the normalised innovation squared, NIS, at 99.9 %):
//   barometer  p = p_std(z) + b_p,                     H = [dp/dz on dz, 1 on db_p]
//   altimeter  r = z / c + (x_s - x_cm),  c = (R x_b)_z (cosine of the beam from nadir)
//              H_dz = 1/c,  H_dtheta = (z/c^2) e_z^T R [x_b]x
//   GNSS       r_L, v_L,                                H = [I 0; 0 I]
// Covariance update in Joseph form; error injected, then P <- G P G^T with
// G_thetatheta = I - [dtheta/2]x (Sola section 7.2).
//
// Delayed measurements: every measurement carries its measurement time. The
// filter keeps a short history of its nominal states on the 10 ms grid,
// together with Psi_j = Phi(now, t_j)^-1. A measurement from t_j is predicted
// from the stored nominal state, and maps to the current error state through
// H_now = H Psi_j. After each correction dx, the stored nominal states are
// shifted by Psi_j dx so that later delayed measurements stay consistent.
// Process noise between t_j and now is ignored in this mapping (an approximation
// that slightly overstates the information in late measurements).
#pragma once

#include <cstddef>
#include <deque>
#include <vector>

#include "core/matrix.hpp"
#include "core/quaternion.hpp"
#include "core/vec3.hpp"
#include "fsw/std_atmosphere.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

inline constexpr std::size_t kN = interfaces::kNavStates;
using StateMatrix = core::Matrix<kN, kN>;
using ErrorVector = core::Vector<kN>;

struct NavConfig {
    // Sensor noise model assumed by the filter (may differ from the truth models).
    double accel_vrw{0.0}, accel_bias_sigma{0.0}, accel_bias_rw{0.0};
    double accel_scale_factor_sigma{0.0}, accel_misalignment_sigma{0.0};  // initial sigma of k_a
    double gyro_arw{0.0}, gyro_bias_sigma{0.0}, gyro_bias_rw{0.0};
    double baro_noise_pa{0.0}, baro_bias_sigma_pa{0.0};
    double altimeter_noise_m{0.0}, altimeter_noise_per_metre{0.0}, altimeter_mount_x_m{0.0};
    double gnss_horizontal_sigma_m{0.0}, gnss_vertical_sigma_m{0.0}, gnss_velocity_sigma_m_s{0.0};
    // Initial uncertainty (pad alignment).
    double init_position_sigma_m{0.0}, init_velocity_sigma_m_s{0.0};
    double init_tilt_sigma_rad{0.0}, init_heading_sigma_rad{0.0};
    // Centre of mass vs usable propellant (from the vehicle's mass-property table).
    std::vector<double> cm_table_usable_propellant_kg;
    std::vector<double> cm_table_x_m;
    double earth_radius_m{6356766.0};
    double gravity_m_s2{9.80665};
};

struct NominalState {
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    core::Vec3 b_a{};
    core::Vec3 b_g{};
    double b_p{0.0};
    core::Vec3 k_a{};
};

// ---- Building blocks, exposed so that each can be tested on its own ----------

// Applies an error-state correction to a nominal state (q <- q (x) Exp(dtheta)).
void inject_error(NominalState& x, const ErrorVector& dx);

// Nominal propagation over one IMU sample; returns the error-state transition F
// and process noise Q for the step.
struct PropagationResult {
    StateMatrix F;
    StateMatrix Q;
};
[[nodiscard]] PropagationResult propagate_nominal(NominalState& x, const interfaces::ImuSample& s,
                                                  const NavConfig& cfg);

// Measurement predictions and their Jacobians with respect to the error state.
struct ScalarPrediction {
    double value{0.0};
    core::Matrix<1, kN> H{};
    bool usable{true};
};
[[nodiscard]] ScalarPrediction predict_baro(const NominalState& x, const StdAtmosphere& atm);
// offset = altimeter mount x minus CoM x (structural frame).
[[nodiscard]] ScalarPrediction predict_altimeter(const NominalState& x, double offset);

// Chi-square 99.9 % quantiles for the innovation gate (standard tables;
// python/tests/test_navigation_campaign.py checks them against SciPy).
inline constexpr double kGate1Dof = 10.828;
inline constexpr double kGate6Dof = 22.458;

class Navigator {
public:
    explicit Navigator(const NavConfig& cfg);

    // One flight-software cycle: initialise from the pad alignment, propagate
    // with the new IMU sample, then process every measurement that is due.
    void step(const interfaces::SensorPacket& packet);

    [[nodiscard]] bool initialised() const { return initialised_; }
    [[nodiscard]] interfaces::NavTelemetry telemetry() const;
    [[nodiscard]] const NominalState& state() const { return x_; }
    [[nodiscard]] const StateMatrix& covariance() const { return p_; }
    [[nodiscard]] double time() const { return t_; }

    // ---- Fault responses (Phase 8c, decided by the fault monitor) ----------------
    enum class Sensor { Baro = 0, Altimeter = 1, Gnss = 2 };
    // Stop using a sensor for the rest of the flight (it failed its consistency check).
    void isolate(Sensor s) { isolated_[static_cast<std::size_t>(s)] = true; }
    [[nodiscard]] bool isolated(Sensor s) const { return isolated_[static_cast<std::size_t>(s)]; }
    // Estimator divergence: replace position and velocity by a GNSS fix, reset their
    // covariance to the fix's and their correlations to zero, and drop the history
    // (stored past states are no longer consistent with the new present).
    void reset_position_velocity(const core::Vec3& r_L, const core::Vec3& v_L, double sigma_h_m, double sigma_v_m,
                                 double sigma_vel_m_s);
    // Bridge a gap in the IMU samples (lost packets, dropout) by propagating the gap
    // with the last measured specific force and rate before the new sample.
    void set_bridge_imu_gaps(bool on) { bridge_gaps_ = on; }
    [[nodiscard]] double last_gap_s() const { return last_gap_s_; }  // > 0: a gap was bridged this cycle
    // TEST HOOK (flagged in the scenario as a fault injection): corrupt the estimate.
    void corrupt_for_test(const core::Vec3& dr, const core::Vec3& dv) {
        x_.r_L += dr;
        x_.v_L += dv;
    }

private:
    struct HistoryEntry {
        double t{0.0};
        NominalState x;
        StateMatrix psi;  // Phi(now, t)^-1
    };
    struct Pending {
        enum class Kind { Baro, Altimeter, Gnss } kind{Kind::Baro};
        double t_meas{0.0};
        double value{0.0};
        core::Vec3 r{};
        core::Vec3 v{};
    };

    void initialise(const interfaces::AlignmentSample& a);
    void propagate(const interfaces::ImuSample& s);
    void process_due();
    template <std::size_t M>
    void update(const char* sensor, double t_meas, const core::Matrix<M, kN>& h_at_t,
                const core::Vector<M>& innovation, const core::Matrix<M, M>& r, std::size_t history_index,
                double gate);
    void inject(const ErrorVector& dx);
    [[nodiscard]] double cm_x(double propellant_kg) const;

    NavConfig cfg_;
    StdAtmosphere atm_;
    bool initialised_{false};
    double t_{0.0};
    NominalState x_;
    StateMatrix p_{};
    std::deque<HistoryEntry> history_;
    std::vector<Pending> pending_;
    double propellant_kg_{0.0};
    std::vector<interfaces::NisRecord> nis_;
    bool isolated_[3]{false, false, false};
    bool bridge_gaps_{false};
    double last_gap_s_{0.0};
    interfaces::ImuSample last_imu_{};
    bool have_last_imu_{false};
};

}  // namespace vtvl::fsw
