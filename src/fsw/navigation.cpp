#include "fsw/navigation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "core/mat3.hpp"

namespace vtvl::fsw {
namespace {

using core::Mat3;
using core::Vec3;

// Error-state indices.
constexpr std::size_t kR = 0;
constexpr std::size_t kV = 3;
constexpr std::size_t kTh = 6;
constexpr std::size_t kBa = 9;
constexpr std::size_t kBg = 12;
constexpr std::size_t kBp = 15;
constexpr std::size_t kKa = 16;

// History length: longer than the largest measurement delay (GNSS 0.1 s) plus
// the time a measurement waits for the IMU, on the 10 ms filter grid.
constexpr std::size_t kHistory = 40;
constexpr double kTimeMatch = 1e-6;  // [s] measurement times are on the 10 ms grid

Mat3 diag3(double v) { return Mat3::diagonal(v, v, v); }

Vec3 gravity_at(const Vec3& r, const NavConfig& cfg) {
    const double k = cfg.earth_radius_m / (cfg.earth_radius_m + r.z);
    return {0.0, 0.0, -cfg.gravity_m_s2 * k * k};
}

}  // namespace

void inject_error(NominalState& x, const ErrorVector& d) {
    x.r_L = x.r_L + d.segment3(kR);
    x.v_L = x.v_L + d.segment3(kV);
    x.q_LB = core::normalized(x.q_LB * core::from_rotation_vector(d.segment3(kTh)));
    x.b_a = x.b_a + d.segment3(kBa);
    x.b_g = x.b_g + d.segment3(kBg);
    x.b_p += d.a[kBp];
    x.k_a = x.k_a + d.segment3(kKa);
}

PropagationResult propagate_nominal(NominalState& x, const interfaces::ImuSample& s, const NavConfig& cfg) {
    const double dt = s.dt_s;
    const Vec3 w = (1.0 / dt) * s.delta_theta_B - x.b_g;
    const double f_axial = s.delta_v_B.x / dt;  // measured axial specific force
    const Vec3 f = (1.0 / dt) * s.delta_v_B - x.b_a - f_axial * x.k_a;
    const Mat3 r0 = core::to_rotation_matrix(x.q_LB);
    const core::Quaternion dq = core::from_rotation_vector(dt * w);
    x.q_LB = core::normalized(x.q_LB * dq);
    const Mat3 r1 = core::to_rotation_matrix(x.q_LB);
    const Vec3 a = 0.5 * (r0 * f + r1 * f) + gravity_at(x.r_L, cfg);
    x.r_L = x.r_L + dt * x.v_L + (0.5 * dt * dt) * a;
    x.v_L = x.v_L + dt * a;

    PropagationResult out;
    out.F = StateMatrix::identity();
    out.F.set_block3(kR, kV, diag3(dt));
    out.F.set_block3(kV, kTh, -dt * (r0 * core::skew(f)));
    out.F.set_block3(kV, kBa, -dt * r0);
    out.F.set_block3(kV, kKa, -(dt * f_axial) * r0);
    out.F.set_block3(kTh, kTh, core::transpose(core::to_rotation_matrix(dq)));
    out.F.set_block3(kTh, kBg, diag3(-dt));
    out.Q = StateMatrix::zero();
    out.Q.set_block3(kV, kV, diag3(cfg.accel_vrw * cfg.accel_vrw * dt));
    out.Q.set_block3(kTh, kTh, diag3(cfg.gyro_arw * cfg.gyro_arw * dt));
    out.Q.set_block3(kBa, kBa, diag3(cfg.accel_bias_rw * cfg.accel_bias_rw * dt));
    out.Q.set_block3(kBg, kBg, diag3(cfg.gyro_bias_rw * cfg.gyro_bias_rw * dt));
    return out;
}

ScalarPrediction predict_baro(const NominalState& x, const StdAtmosphere& atm) {
    const StdAtmospherePoint a = atm.at(x.r_L.z);
    ScalarPrediction p;
    p.value = a.pressure_pa + x.b_p;
    p.H(0, kR + 2) = a.dp_dz_pa_m;
    p.H(0, kBp) = 1.0;
    return p;
}

ScalarPrediction predict_altimeter(const NominalState& x, double offset) {
    const Mat3 rot = core::to_rotation_matrix(x.q_LB);
    const double c = (rot * Vec3{1.0, 0.0, 0.0}).z;  // cosine of the beam angle from nadir
    ScalarPrediction p;
    if (c < 0.5) {
        p.usable = false;  // the estimate says the beam misses the ground: do not use it
        return p;
    }
    p.value = x.r_L.z / c + offset;
    p.H(0, kR + 2) = 1.0 / c;
    // dc/dtheta = -e_z^T R [x_b]x, so d(range)/dtheta = (z / c^2) e_z^T R [x_b]x.
    const Mat3 rx = rot * core::skew(Vec3{1.0, 0.0, 0.0});
    const double k = x.r_L.z / (c * c);
    p.H(0, kTh) = k * rx.m[2][0];
    p.H(0, kTh + 1) = k * rx.m[2][1];
    p.H(0, kTh + 2) = k * rx.m[2][2];
    return p;
}

Navigator::Navigator(const NavConfig& cfg) : cfg_(cfg), atm_(cfg.earth_radius_m) {}

double Navigator::cm_x(double propellant_kg) const {
    const auto& xs = cfg_.cm_table_usable_propellant_kg;
    const auto& ys = cfg_.cm_table_x_m;
    if (xs.empty()) {
        return 0.0;
    }
    if (propellant_kg <= xs.front()) {
        return ys.front();
    }
    if (propellant_kg >= xs.back()) {
        return ys.back();
    }
    std::size_t i = 1;
    while (xs[i] < propellant_kg) {
        ++i;
    }
    const double f = (propellant_kg - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[i - 1] + f * (ys[i] - ys[i - 1]);
}

void Navigator::initialise(const interfaces::AlignmentSample& a) {
    x_ = NominalState{};
    x_.r_L = a.r_L;
    x_.v_L = a.v_L;
    x_.q_LB = a.q_LB;
    t_ = a.t_meas_s;
    p_ = StateMatrix::zero();
    p_.set_block3(kR, kR, diag3(cfg_.init_position_sigma_m * cfg_.init_position_sigma_m));
    p_.set_block3(kV, kV, diag3(cfg_.init_velocity_sigma_m_s * cfg_.init_velocity_sigma_m_s));
    // Body attitude error: heading about x_b (the vertical when upright), tilt about y_b, z_b.
    const double h2 = cfg_.init_heading_sigma_rad * cfg_.init_heading_sigma_rad;
    const double t2 = cfg_.init_tilt_sigma_rad * cfg_.init_tilt_sigma_rad;
    p_.set_block3(kTh, kTh, Mat3::diagonal(h2, t2, t2));
    p_.set_block3(kBa, kBa, diag3(cfg_.accel_bias_sigma * cfg_.accel_bias_sigma));
    p_.set_block3(kBg, kBg, diag3(cfg_.gyro_bias_sigma * cfg_.gyro_bias_sigma));
    p_(kBp, kBp) = cfg_.baro_bias_sigma_pa * cfg_.baro_bias_sigma_pa;
    const double sf2 = cfg_.accel_scale_factor_sigma * cfg_.accel_scale_factor_sigma;
    const double mis2 = cfg_.accel_misalignment_sigma * cfg_.accel_misalignment_sigma;
    p_.set_block3(kKa, kKa, Mat3::diagonal(sf2, mis2, mis2));
    history_.clear();
    history_.push_back({t_, x_, StateMatrix::identity()});
    initialised_ = true;
}

void Navigator::propagate(const interfaces::ImuSample& s) {
    const PropagationResult pr = propagate_nominal(x_, s, cfg_);
    t_ = s.t_meas_s;
    p_ = core::symmetrized(pr.F * p_ * core::transpose(pr.F) + pr.Q);
    const StateMatrix& fm = pr.F;

    // History: Psi_j = Phi(now, t_j)^-1 grows by F^-1 on the right.
    const StateMatrix f_inv = core::inverse(fm);
    for (auto& e : history_) {
        e.psi = e.psi * f_inv;
    }
    history_.push_back({t_, x_, StateMatrix::identity()});
    while (history_.size() > kHistory) {
        history_.pop_front();
    }
}

void Navigator::inject(const ErrorVector& dx) {
    inject_error(x_, dx);
    // Keep the stored past states consistent with the corrected present.
    for (auto& e : history_) {
        inject_error(e.x, e.psi * dx);
    }
    // Reset of the attitude error (Sola 7.2): P <- G P G^T, G_thth = I - [dtheta/2]x.
    StateMatrix g = StateMatrix::identity();
    g.set_block3(kTh, kTh, Mat3::identity() + core::skew(-0.5 * dx.segment3(kTh)));
    p_ = core::symmetrized(g * p_ * core::transpose(g));
}

template <std::size_t M>
void Navigator::update(const char* sensor, double t_meas, const core::Matrix<M, kN>& h_at_t,
                       const core::Vector<M>& innovation, const core::Matrix<M, M>& r, std::size_t history_index,
                       double gate) {
    const core::Matrix<M, kN> h = h_at_t * history_[history_index].psi;
    const core::Matrix<kN, M> pht = p_ * core::transpose(h);
    const core::Matrix<M, M> s = core::symmetrized(h * pht + r);
    core::Matrix<M, M> l;
    if (!core::cholesky(s, l)) {
        // Cannot happen with positive measurement noise; refuse rather than crash.
        nis_.push_back({sensor, t_meas, -1.0, static_cast<int>(M), false});
        return;
    }
    const double nis = core::mahalanobis_squared(s, innovation);
    const bool accept = std::isfinite(nis) && nis <= gate;
    nis_.push_back({sensor, t_meas, nis, static_cast<int>(M), accept});
    if constexpr (M == 6) {
        // GNSS: the velocity part on its own (rows 3..5), for the fault monitor.
        core::Matrix<3, 3> sv;
        core::Vector<3> yv;
        for (std::size_t i = 0; i < 3; ++i) {
            yv.a[i] = innovation.a[3 + i];
            for (std::size_t j = 0; j < 3; ++j) {
                sv(i, j) = s(3 + i, 3 + j);
            }
        }
        nis_.back().nis_velocity = core::mahalanobis_squared(sv, yv);
    }
    if (!accept) {
        return;
    }
    // K = P H^T S^-1, computed as (S^-1 H P)^T (S and P are symmetric).
    const core::Matrix<kN, M> k = core::transpose(core::spd_solve(s, core::transpose(pht)));
    const ErrorVector dx = k * innovation;
    const StateMatrix ikh = StateMatrix::identity() - k * h;
    p_ = core::symmetrized(ikh * p_ * core::transpose(ikh) + k * r * core::transpose(k));
    inject(dx);
}

void Navigator::process_due() {
    std::vector<Pending> keep;
    for (const Pending& m : pending_) {
        if (m.t_meas > t_ + kTimeMatch) {
            keep.push_back(m);  // newer than the latest IMU sample: wait
            continue;
        }
        std::size_t j = history_.size();
        for (std::size_t i = 0; i < history_.size(); ++i) {
            if (std::abs(history_[i].t - m.t_meas) < kTimeMatch) {
                j = i;
            }
        }
        if (j == history_.size()) {
            continue;  // older than the history (or off the grid): dropped
        }
        const NominalState& xj = history_[j].x;
        if (m.kind == Pending::Kind::Baro) {
            const ScalarPrediction pr = predict_baro(xj, atm_);
            core::Vector<1> y;
            y.a[0] = m.value - pr.value;
            core::Matrix<1, 1> r;
            r(0, 0) = cfg_.baro_noise_pa * cfg_.baro_noise_pa;
            update<1>("baro", m.t_meas, pr.H, y, r, j, kGate1Dof);
        } else if (m.kind == Pending::Kind::Altimeter) {
            const ScalarPrediction pr = predict_altimeter(xj, cfg_.altimeter_mount_x_m - cm_x(propellant_kg_));
            if (!pr.usable) {
                continue;
            }
            core::Vector<1> y;
            y.a[0] = m.value - pr.value;
            const double sigma = cfg_.altimeter_noise_m + cfg_.altimeter_noise_per_metre * m.value;
            core::Matrix<1, 1> r;
            r(0, 0) = sigma * sigma;
            update<1>("altimeter", m.t_meas, pr.H, y, r, j, kGate1Dof);
        } else {
            core::Matrix<6, kN> h;
            for (std::size_t i = 0; i < 6; ++i) {
                h(i, kR + i) = 1.0;  // r then v: indices 0..5
            }
            core::Vector<6> y;
            y.set_segment3(0, m.r - xj.r_L);
            y.set_segment3(3, m.v - xj.v_L);
            core::Matrix<6, 6> r;
            const double sh = cfg_.gnss_horizontal_sigma_m;
            const double sv = cfg_.gnss_vertical_sigma_m;
            const double sw = cfg_.gnss_velocity_sigma_m_s;
            r(0, 0) = sh * sh;
            r(1, 1) = sh * sh;
            r(2, 2) = sv * sv;
            r(3, 3) = sw * sw;
            r(4, 4) = sw * sw;
            r(5, 5) = sw * sw;
            update<6>("gnss", m.t_meas, h, y, r, j, kGate6Dof);
        }
    }
    pending_ = keep;
}

void Navigator::step(const interfaces::SensorPacket& packet) {
    nis_.clear();
    if (packet.propellant.fresh) {
        propellant_kg_ = packet.propellant.value;
    }
    if (!initialised_) {
        if (packet.alignment.fresh) {
            initialise(packet.alignment);
        }
        return;
    }
    last_gap_s_ = 0.0;
    if (packet.imu.fresh) {
        // Gap before this sample (samples lost): bridge it with the last measured
        // specific force and rate, so the velocity change over the gap is not lost.
        const double gap = (packet.imu.t_meas_s - packet.imu.dt_s) - t_;
        if (bridge_gaps_ && have_last_imu_ && gap > 0.5 * packet.imu.dt_s && last_imu_.dt_s > 0.0) {
            interfaces::ImuSample b;
            b.t_meas_s = packet.imu.t_meas_s - packet.imu.dt_s;
            b.dt_s = gap;
            b.delta_v_B = (gap / last_imu_.dt_s) * last_imu_.delta_v_B;
            b.delta_theta_B = (gap / last_imu_.dt_s) * last_imu_.delta_theta_B;
            propagate(b);
            last_gap_s_ = gap;
        }
        propagate(packet.imu);
        last_imu_ = packet.imu;
        have_last_imu_ = true;
    }
    if (packet.baro.fresh && !isolated_[0]) {
        pending_.push_back({Pending::Kind::Baro, packet.baro.t_meas_s, packet.baro.value, {}, {}});
    }
    if (packet.altimeter.fresh && packet.altimeter.valid && !isolated_[1]) {
        pending_.push_back({Pending::Kind::Altimeter, packet.altimeter.t_meas_s, packet.altimeter.value, {}, {}});
    }
    if (packet.gnss.fresh && !isolated_[2]) {
        pending_.push_back({Pending::Kind::Gnss, packet.gnss.t_meas_s, 0.0, packet.gnss.r_L, packet.gnss.v_L});
    }
    process_due();
}

void Navigator::reset_position_velocity(const core::Vec3& r_L, const core::Vec3& v_L, double sigma_h_m,
                                        double sigma_v_m, double sigma_vel_m_s) {
    x_.r_L = r_L;
    x_.v_L = v_L;
    // Every correlation is dropped (they described the diverged estimate). Attitude
    // and IMU biases go back to their initial (pad) uncertainty, so the filter can
    // re-learn them: a growing IMU error is the usual cause of the divergence.
    StateMatrix d{};
    for (std::size_t i = 0; i < kN; ++i) {
        d(i, i) = p_(i, i);
    }
    p_ = d;
    p_.set_block3(kTh, kTh, Mat3::diagonal(cfg_.init_heading_sigma_rad * cfg_.init_heading_sigma_rad,
                                            cfg_.init_tilt_sigma_rad * cfg_.init_tilt_sigma_rad,
                                            cfg_.init_tilt_sigma_rad * cfg_.init_tilt_sigma_rad));
    p_.set_block3(kBa, kBa, diag3(cfg_.accel_bias_sigma * cfg_.accel_bias_sigma));
    p_.set_block3(kBg, kBg, diag3(cfg_.gyro_bias_sigma * cfg_.gyro_bias_sigma));
    p_(0, 0) = sigma_h_m * sigma_h_m;
    p_(1, 1) = sigma_h_m * sigma_h_m;
    p_(2, 2) = sigma_v_m * sigma_v_m;
    for (std::size_t i = 3; i < 6; ++i) {
        p_(i, i) = sigma_vel_m_s * sigma_vel_m_s;
    }
    pending_.clear();
    history_.clear();
    history_.push_back({t_, x_, StateMatrix::identity()});
}

interfaces::NavTelemetry Navigator::telemetry() const {
    interfaces::NavTelemetry n;
    n.valid = initialised_;
    n.t_s = t_;
    n.r_L = x_.r_L;
    n.v_L = x_.v_L;
    n.q_LB = x_.q_LB;
    n.accel_bias_B = x_.b_a;
    n.gyro_bias_B = x_.b_g;
    n.baro_bias_pa = x_.b_p;
    n.accel_axial_coupling = x_.k_a;
    n.P = p_;
    n.nis = nis_;
    return n;
}

}  // namespace vtvl::fsw
