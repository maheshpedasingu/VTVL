// Phase 5b: navigation filter (M-12; NAV-01, NAV-03) and its building blocks.
// The statistical consistency gate (NAV-02) is python/tests/test_navigation_campaign.py;
// these tests cover what statistics cannot see (effects far below the noise).
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <vector>

#include "core/matrix.hpp"
#include "core/quaternion.hpp"
#include "fsw/navigation.hpp"
#include "fsw/std_atmosphere.hpp"
#include "world/atmosphere.hpp"
#include "world/rigid_body.hpp"

using vtvl::core::Vec3;
using vtvl::fsw::ErrorVector;
using vtvl::fsw::NavConfig;
using vtvl::fsw::Navigator;
using vtvl::fsw::NominalState;

namespace {

constexpr double kPi = std::numbers::pi;

// Error-state difference b "minus" a: the inverse of inject_error.
ErrorVector difference(const NominalState& a, const NominalState& b) {
    ErrorVector d;
    d.set_segment3(0, b.r_L - a.r_L);
    d.set_segment3(3, b.v_L - a.v_L);
    d.set_segment3(6, vtvl::core::to_rotation_vector(vtvl::core::conjugate(a.q_LB) * b.q_LB));
    d.set_segment3(9, b.b_a - a.b_a);
    d.set_segment3(12, b.b_g - a.b_g);
    d.a[15] = b.b_p - a.b_p;
    d.set_segment3(16, b.k_a - a.k_a);
    return d;
}

NominalState tilted_state() {
    NominalState x;
    x.r_L = {12.0, -7.0, 50.0};
    x.v_L = {3.0, -1.0, -8.0};
    x.q_LB = vtvl::core::from_axis_angle(vtvl::core::normalized(Vec3{0.3, 1.0, 0.0}), 20.0 * kPi / 180.0) *
             vtvl::world::upright_attitude();
    x.b_a = {0.01, -0.02, 0.005};
    x.b_g = {1e-4, -2e-4, 5e-5};
    x.b_p = 12.0;
    x.k_a = {2e-4, -3e-4, 1e-4};
    return x;
}

NavConfig config() {
    NavConfig c;
    c.accel_vrw = 8.3e-4;
    c.accel_bias_sigma = 0.01;
    c.accel_bias_rw = 1e-4;
    c.accel_scale_factor_sigma = 3e-4;
    c.accel_misalignment_sigma = 5e-4;
    c.gyro_arw = 4.4e-5;
    c.gyro_bias_sigma = 2.4e-5;
    c.gyro_bias_rw = 2e-6;
    c.baro_noise_pa = 5.0;
    c.baro_bias_sigma_pa = 20.0;
    c.altimeter_noise_m = 0.05;
    c.altimeter_noise_per_metre = 0.005;
    c.altimeter_mount_x_m = -1.0;
    c.gnss_horizontal_sigma_m = 1.5;
    c.gnss_vertical_sigma_m = 3.0;
    c.gnss_velocity_sigma_m_s = 0.1;
    c.init_position_sigma_m = 0.5;
    c.init_velocity_sigma_m_s = 0.01;
    c.init_tilt_sigma_rad = 1e-3;
    c.init_heading_sigma_rad = 5e-3;
    c.cm_table_usable_propellant_kg = {0.0, 2400.0};
    c.cm_table_x_m = {4.2890, 3.3603};
    return c;
}

vtvl::interfaces::ImuSample imu(double t, const Vec3& f_B, const Vec3& w_B, double dt = 0.01) {
    vtvl::interfaces::ImuSample s;
    s.t_meas_s = t;
    s.dt_s = dt;
    s.delta_v_B = dt * f_B;
    s.delta_theta_B = dt * w_B;
    s.fresh = true;
    return s;
}

}  // namespace

// ---- Matrix library -------------------------------------------------------------
TEST(Matrix, InverseCholeskyAndSolve) {
    vtvl::core::Matrix<4, 4> a;
    const double v[16] = {4, 1, 0.5, 0.2, 1, 3, 0.3, 0.1, 0.5, 0.3, 2, 0.4, 0.2, 0.1, 0.4, 1.5};
    for (std::size_t i = 0; i < 16; ++i) {
        a.a[i] = v[i];
    }
    const auto ai = vtvl::core::inverse(a);
    const auto id = a * ai;
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            EXPECT_NEAR(id(i, j), i == j ? 1.0 : 0.0, 1e-14);
        }
    }
    vtvl::core::Vector<4> b;
    b.a = {1.0, -2.0, 0.5, 3.0};
    const auto x = vtvl::core::spd_solve(a, b);
    const auto back = a * x;
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_NEAR(back.a[i], b.a[i], 1e-14);
    }
    // x^T A^-1 x by two routes
    const auto y = ai * b;
    double direct = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
        direct += b.a[i] * y.a[i];
    }
    EXPECT_NEAR(vtvl::core::mahalanobis_squared(a, b), direct, 1e-13);
    vtvl::core::Matrix<4, 4> l;
    a(3, 3) = -1.0;
    EXPECT_FALSE(vtvl::core::cholesky(a, l));  // not positive definite
}

// ---- The flight software's own atmosphere ----------------------------------------
TEST(FswAtmosphere, AgreesWithTheWorldModelAndItsSlopeIsTheDerivative) {
    const vtvl::fsw::StdAtmosphere fsw(6356766.0);
    for (double z = 0.0; z < 80000.0; z += 997.0) {
        const auto w = vtvl::world::ussa1976_state(z, 6356766.0);
        const auto f = fsw.at(z);
        EXPECT_NEAR(f.pressure_pa / w.pressure_pa, 1.0, 3e-6) << z;  // published vs chained base pressures
        const double fd = (fsw.at(z + 0.01).pressure_pa - fsw.at(z - 0.01).pressure_pa) / 0.02;
        EXPECT_NEAR(f.dp_dz_pa_m / fd, 1.0, 1e-6) << z;
    }
    EXPECT_GT(fsw.at(-20.0).pressure_pa, 101325.0);  // below sea level: still defined
}

// ---- Measurement Jacobians against finite differences ---------------------------
TEST(NavJacobian, BarometerAndAltimeterMatchFiniteDifferences) {
    const vtvl::fsw::StdAtmosphere atm(6356766.0);
    const NominalState x = tilted_state();
    const auto check = [&](auto predict) {
        const auto p0 = predict(x);
        ASSERT_TRUE(p0.usable);
        for (std::size_t i = 0; i < vtvl::fsw::kN; ++i) {
            const double eps = (i >= 6 && i < 9) ? 1e-6 : 1e-4;
            ErrorVector d;
            d.a[i] = eps;
            NominalState xp = x;
            vtvl::fsw::inject_error(xp, d);
            d.a[i] = -eps;
            NominalState xm = x;
            vtvl::fsw::inject_error(xm, d);
            const double fd = (predict(xp).value - predict(xm).value) / (2.0 * eps);
            EXPECT_NEAR(p0.H(0, i), fd, 1e-6 * (1.0 + std::abs(fd))) << "state " << i;
        }
    };
    check([&](const NominalState& s) { return vtvl::fsw::predict_baro(s, atm); });
    check([&](const NominalState& s) { return vtvl::fsw::predict_altimeter(s, -4.4); });
    // At 20 deg of tilt the altimeter's attitude sensitivity is large: a missing
    // term would show here (upright it vanishes, so a vertical flight cannot see it).
    const auto alt = vtvl::fsw::predict_altimeter(x, -4.4);
    EXPECT_GT(std::abs(alt.H(0, 7)) + std::abs(alt.H(0, 8)), 10.0);
}

// ---- Propagation: F against finite differences of the nominal propagation --------
TEST(NavPropagation, TransitionMatrixMatchesFiniteDifferences) {
    const NavConfig cfg = config();
    const NominalState x0 = tilted_state();
    const auto s = imu(0.01, {14.0, 0.3, -0.2}, {0.05, -0.2, 0.1});
    NominalState xa = x0;
    const auto pr = vtvl::fsw::propagate_nominal(xa, s, cfg);
    for (std::size_t i = 0; i < vtvl::fsw::kN; ++i) {
        const double eps = 1e-6;
        ErrorVector d;
        d.a[i] = eps;
        NominalState xp = x0;
        vtvl::fsw::inject_error(xp, d);
        (void)vtvl::fsw::propagate_nominal(xp, s, cfg);
        const ErrorVector got = difference(xa, xp);
        for (std::size_t r = 0; r < vtvl::fsw::kN; ++r) {
            // F is first order in dt: allow O(dt^2) terms (dt = 0.01 s, |f| ~ 14 m/s^2).
            EXPECT_NEAR(got.a[r] / eps, pr.F(r, i), 2e-3) << "row " << r << " col " << i;
        }
    }
}

// ---- Delayed measurements: same answer as processing them on time ----------------
// With no process noise, updating at time t_j and propagating to now is the same
// as propagating to now and updating with H Psi_j. Two measurements are delayed,
// so the second also needs the history corrected after the first.
TEST(NavDelay, DelayedUpdatesEqualOnTimeUpdates) {
    NavConfig cfg = config();
    cfg.accel_vrw = cfg.gyro_arw = cfg.accel_bias_rw = cfg.gyro_bias_rw = 0.0;  // Q = 0
    const Vec3 f_B{14.0, 0.2, -0.1};
    const Vec3 w_B{0.02, -0.05, 0.03};

    // Truth by propagating the same perfect IMU (no biases).
    std::vector<NominalState> truth(41);
    truth[0].r_L = {0.0, 0.0, 100.0};
    truth[0].v_L = {1.0, 0.0, 20.0};
    truth[0].q_LB = vtvl::world::upright_attitude();
    for (std::size_t k = 1; k <= 40; ++k) {
        truth[k] = truth[k - 1];
        (void)vtvl::fsw::propagate_nominal(truth[k], imu(0.01 * static_cast<double>(k), f_B, w_B), cfg);
    }
    const auto gnss = [&](std::size_t k) {
        vtvl::interfaces::GnssSample g;
        g.t_meas_s = 0.01 * static_cast<double>(k);
        g.r_L = truth[k].r_L + Vec3{0.03, -0.02, 0.05};
        g.v_L = truth[k].v_L + Vec3{0.01, 0.0, -0.01};
        g.fresh = true;
        return g;
    };
    const auto run = [&](bool delayed) {
        Navigator nav(cfg);
        for (std::size_t k = 0; k <= 40; ++k) {
            vtvl::interfaces::SensorPacket p;
            p.t_s = 0.01 * static_cast<double>(k);
            if (k == 0) {
                p.alignment = {0.0, truth[0].r_L, truth[0].v_L, truth[0].q_LB, true};
            } else {
                p.imu = imu(p.t_s, f_B, w_B);
            }
            if (delayed && k == 40) {
                p.gnss = gnss(30);  // two measurements delivered late, in one cycle:
                nav.step(p);        // the first here,
                p.imu.fresh = false;
                p.gnss = gnss(35);  // the second straight after (same cycle, no new IMU)
                nav.step(p);
                continue;
            }
            if (!delayed && (k == 30 || k == 35)) {
                p.gnss = gnss(k);
            }
            nav.step(p);
        }
        return nav;
    };
    const Navigator a = run(true);
    const Navigator b = run(false);
    ASSERT_NEAR(a.time(), 0.40, 1e-12);
    const ErrorVector d = difference(b.state(), a.state());
    for (std::size_t i = 0; i < vtvl::fsw::kN; ++i) {
        EXPECT_NEAR(d.a[i], 0.0, 1e-7) << "state " << i;
    }
    for (std::size_t i = 0; i < vtvl::fsw::kN; ++i) {
        for (std::size_t j = 0; j < vtvl::fsw::kN; ++j) {
            const double scale = std::sqrt(b.covariance()(i, i) * b.covariance()(j, j));
            // Second-order difference: the delayed filter propagated the steps after
            // t_j about the uncorrected trajectory (measured: up to 4e-6 of scale).
            EXPECT_NEAR(a.covariance()(i, j), b.covariance()(i, j), 2e-5 * scale) << i << "," << j;
        }
    }
}

// ---- Innovation gating and dropout (NAV-03) --------------------------------------
namespace {
struct StaticRig {
    NavConfig cfg = config();
    Navigator nav{cfg};
    int k = 0;
    const Vec3 r0{0.0, 0.0, 0.0};
    StaticRig() {
        vtvl::interfaces::SensorPacket p;
        p.alignment = {0.0, r0, {}, vtvl::world::upright_attitude(), true};
        nav.step(p);
    }
    // One cycle of a vehicle at rest on the pad (+g along x_b), optionally with GNSS.
    void cycle(bool with_gnss, const Vec3& gnss_offset = {}) {
        ++k;
        vtvl::interfaces::SensorPacket p;
        p.t_s = 0.01 * k;
        p.imu = imu(0.01 * k, {9.80665, 0.0, 0.0}, {});
        if (with_gnss) {
            p.gnss.t_meas_s = 0.01 * k;
            p.gnss.r_L = r0 + gnss_offset;
            p.gnss.fresh = true;
        }
        nav.step(p);
    }
};
}  // namespace

TEST(NavGate, OutlierIsRejectedAndLeavesTheEstimateUntouched) {
    StaticRig a;
    StaticRig b;
    for (int i = 0; i < 100; ++i) {
        a.cycle(i % 20 == 0);
        b.cycle(i % 20 == 0);
    }
    a.cycle(true, {100.0, 0.0, 0.0});  // a 100 m outlier
    b.cycle(false);
    const auto t = a.nav.telemetry();
    ASSERT_EQ(t.nis.size(), 1u);
    EXPECT_FALSE(t.nis[0].accepted);
    EXPECT_GT(t.nis[0].nis, vtvl::fsw::kGate6Dof);
    // Untouched means bit-identical to the filter that never saw the outlier.
    // (Compared component by component: a rotation-vector difference would add
    // its own rounding.)
    const NominalState& xa = a.nav.state();
    const NominalState& xb = b.nav.state();
    const double ca[] = {xa.r_L.x, xa.r_L.y, xa.r_L.z, xa.v_L.x, xa.v_L.y, xa.v_L.z, xa.q_LB.w, xa.q_LB.x,
                         xa.q_LB.y, xa.q_LB.z, xa.b_a.x, xa.b_a.y, xa.b_a.z, xa.b_g.x, xa.b_g.y, xa.b_g.z, xa.b_p,
                         xa.k_a.x, xa.k_a.y, xa.k_a.z};
    const double cb[] = {xb.r_L.x, xb.r_L.y, xb.r_L.z, xb.v_L.x, xb.v_L.y, xb.v_L.z, xb.q_LB.w, xb.q_LB.x,
                         xb.q_LB.y, xb.q_LB.z, xb.b_a.x, xb.b_a.y, xb.b_a.z, xb.b_g.x, xb.b_g.y, xb.b_g.z, xb.b_p,
                         xb.k_a.x, xb.k_a.y, xb.k_a.z};
    for (std::size_t i = 0; i < 20; ++i) {
        EXPECT_NEAR(ca[i], cb[i], 0.0) << "component " << i;
    }
    for (std::size_t i = 0; i < vtvl::fsw::kN * vtvl::fsw::kN; ++i) {
        EXPECT_NEAR(a.nav.covariance().a[i], b.nav.covariance().a[i], 0.0);
    }
}

TEST(NavGate, GnssDropoutGrowsUncertaintyWhichRecoversAfterward) {
    StaticRig rig;
    const auto sigma_x = [&]() { return std::sqrt(rig.nav.covariance()(0, 0)); };
    for (int i = 0; i < 500; ++i) {
        rig.cycle(i % 20 == 0);  // 5 s with GNSS at 5 Hz
    }
    const double before = sigma_x();
    for (int i = 0; i < 1000; ++i) {
        rig.cycle(false);  // 10 s without GNSS
    }
    const double during = sigma_x();
    for (int i = 0; i < 500; ++i) {
        rig.cycle(i % 20 == 0);
    }
    const double after = sigma_x();
    EXPECT_GT(during, 1.5 * before);
    EXPECT_LT(after, 0.7 * during);
    EXPECT_TRUE(std::isfinite(after));
}
