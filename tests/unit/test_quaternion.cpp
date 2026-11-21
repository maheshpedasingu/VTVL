// Unit tests for core/quaternion.hpp, including verification case V-05.
//
// The first group pins down the CONVENTION (Hamilton, scalar-first, q_LB maps
// body to local) with cases simple enough to check by hand. If any of these
// fail, the convention has been broken somewhere, which is the most dangerous
// kind of attitude bug (risk RK-02).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "core/frames.hpp"
#include "core/quaternion.hpp"
#include "core/rk4.hpp"
#include "unit/test_support.hpp"

using vtvl::core::Mat3;
using vtvl::core::Quaternion;
using vtvl::core::Vec3;
using vtvl::test::max_abs_diff;

namespace {
constexpr double kPi = std::numbers::pi;
}

// ---- Convention, checked by hand -------------------------------------------

TEST(QuaternionConvention, HamiltonProductIJEqualsK) {
    const Quaternion i{0.0, 1.0, 0.0, 0.0};
    const Quaternion j{0.0, 0.0, 1.0, 0.0};
    const Quaternion k = i * j;  // Hamilton: i j = +k  (JPL convention would give -k)
    EXPECT_NEAR(k.w, 0.0, 0.0);
    EXPECT_NEAR(k.x, 0.0, 0.0);
    EXPECT_NEAR(k.y, 0.0, 0.0);
    EXPECT_NEAR(k.z, 1.0, 0.0);
}

TEST(QuaternionConvention, NinetyDegreesAboutZMapsBodyXToLocalY) {
    // Body yawed +90 deg about local z: the body x axis points along local y (North).
    const Quaternion q_LB = vtvl::core::from_axis_angle(vtvl::core::kZHat, kPi / 2.0);
    const Vec3 x_body_in_L = vtvl::core::rotate(q_LB, vtvl::core::kXHat);
    EXPECT_NEAR(max_abs_diff(x_body_in_L, {0.0, 1.0, 0.0}), 0.0, 1e-15);
}

TEST(QuaternionConvention, MinusNinetyAboutYStandsTheVehicleUpright) {
    // The VTVL-H1 nominal attitude: body x (nose) points along local z (Up).
    const Quaternion q_LB = vtvl::core::from_axis_angle(vtvl::core::kYHat, -kPi / 2.0);
    EXPECT_NEAR(max_abs_diff(vtvl::core::rotate(q_LB, vtvl::core::kXHat), vtvl::core::kZHat), 0.0, 1e-15);
}

// ---- Algebraic properties (random inputs) ----------------------------------

TEST(Quaternion, ProductIsAssociative) {
    vtvl::test::RandomInputs rnd(20);
    for (int n = 0; n < 1000; ++n) {
        const Quaternion a = rnd.rotation(), b = rnd.rotation(), c = rnd.rotation();
        const Quaternion lhs = (a * b) * c;
        const Quaternion rhs = a * (b * c);
        EXPECT_NEAR(vtvl::core::norm(lhs + (-rhs)), 0.0, 1e-15 * 8.0);
    }
}

TEST(Quaternion, TimesConjugateIsIdentity) {
    vtvl::test::RandomInputs rnd(21);
    for (int n = 0; n < 1000; ++n) {
        const Quaternion q = rnd.rotation();
        EXPECT_NEAR(vtvl::core::angle_between(q * vtvl::core::conjugate(q), Quaternion::identity()), 0.0, 1e-15);
    }
}

TEST(Quaternion, RotationMatrixIsProperOrthonormal) {
    vtvl::test::RandomInputs rnd(22);
    for (int n = 0; n < 1000; ++n) {
        const Mat3 r = vtvl::core::to_rotation_matrix(rnd.rotation());
        EXPECT_NEAR(max_abs_diff(vtvl::core::transpose(r) * r, Mat3::identity()), 0.0, 1e-15 * 4.0);
        EXPECT_NEAR(vtvl::core::determinant(r), 1.0, 1e-14);
    }
}

TEST(Quaternion, MatrixRotationEqualsSandwichProduct) {
    // R(q) v must equal the vector part of q (x) [0, v] (x) conj(q).
    vtvl::test::RandomInputs rnd(23);
    for (int n = 0; n < 1000; ++n) {
        const Quaternion q = rnd.rotation();
        const Vec3 v = rnd.vec();
        const Vec3 sandwich = (q * Quaternion::pure(v) * vtvl::core::conjugate(q)).vec();
        EXPECT_NEAR(max_abs_diff(vtvl::core::rotate(q, v), sandwich), 0.0, 1e-13);
    }
}

TEST(Quaternion, CompositionMatchesMatrixProduct) {
    // q_AC = q_AB (x) q_BC  <=>  R_AC = R_AB R_BC
    vtvl::test::RandomInputs rnd(24);
    for (int n = 0; n < 1000; ++n) {
        const Quaternion q_ab = rnd.rotation(), q_bc = rnd.rotation();
        const Mat3 lhs = vtvl::core::to_rotation_matrix(q_ab * q_bc);
        const Mat3 rhs = vtvl::core::to_rotation_matrix(q_ab) * vtvl::core::to_rotation_matrix(q_bc);
        EXPECT_NEAR(max_abs_diff(lhs, rhs), 0.0, 1e-14);
    }
}

TEST(Quaternion, MatrixRoundTripIncludingHalfTurns) {
    vtvl::test::RandomInputs rnd(25);
    for (int n = 0; n < 1000; ++n) {
        const Quaternion q = rnd.rotation();
        EXPECT_NEAR(vtvl::core::angle_between(vtvl::core::from_rotation_matrix(vtvl::core::to_rotation_matrix(q)), q), 0.0,
                    1e-14);
    }
    // 180 degree rotations are where naive matrix-to-quaternion formulas fail.
    for (const Vec3& axis : {vtvl::core::kXHat, vtvl::core::kYHat, vtvl::core::kZHat,
                             vtvl::core::normalized(Vec3{1.0, -2.0, 0.5})}) {
        const Quaternion q = vtvl::core::from_axis_angle(axis, kPi);
        EXPECT_NEAR(vtvl::core::angle_between(vtvl::core::from_rotation_matrix(vtvl::core::to_rotation_matrix(q)), q), 0.0,
                    1e-14);
    }
}

TEST(Quaternion, ExpLogRoundTripFromTinyToNearlyHalfTurn) {
    const Vec3 axis = vtvl::core::normalized(Vec3{0.3, -0.5, 0.8});
    for (const double angle : {1e-12, 1e-8, 1e-5, 1e-3, 0.1, 1.0, 3.0, kPi - 1e-6}) {
        const Vec3 phi = angle * axis;
        const Vec3 back = vtvl::core::to_rotation_vector(vtvl::core::from_rotation_vector(phi));
        EXPECT_NEAR(max_abs_diff(back, phi), 0.0, 1e-15 * 4.0 + 1e-15 * angle * 8.0) << "angle = " << angle;
    }
}

TEST(Quaternion, KinematicsMatchesFiniteDifference) {
    // d/dt q = 0.5 q (x) [0, w]  checked against a central difference of the exact solution.
    const Quaternion q0 = vtvl::core::normalized(Quaternion{0.4, -0.2, 0.7, 0.1});
    const Vec3 w{0.3, -0.6, 0.9};
    const double h = 1e-5;
    const Quaternion qp = q0 * vtvl::core::from_rotation_vector(h * w);
    const Quaternion qm = q0 * vtvl::core::from_rotation_vector(-h * w);
    const Quaternion fd = (1.0 / (2.0 * h)) * (qp + (-qm));
    const Quaternion an = vtvl::core::quaternion_derivative(q0, w);
    EXPECT_NEAR(vtvl::core::norm(fd + (-an)), 0.0, 1e-9);
}

// ---- Verification case V-05 -------------------------------------------------
// Constant body rate for 60 s, RK4 at 1 ms, quaternion renormalised each step.
// Reference: exact solution q(t) = q0 (x) exp(omega t).
// Pass criterion (V&V Plan): angle error < 1e-10 rad; norm drift logged.

TEST(VerificationV05, ConstantBodyRateMatchesClosedForm) {
    const Quaternion q0 = vtvl::core::from_axis_angle(vtvl::core::kYHat, -kPi / 2.0);  // upright
    const Vec3 omega_B{0.3, -0.2, 0.5};                                                  // rad/s
    const double dt = 1e-3;
    const int steps = 60000;

    const auto f = [&omega_B](double /*t*/, const Quaternion& q) {
        return vtvl::core::quaternion_derivative(q, omega_B);
    };

    Quaternion q = q0;
    double max_norm_drift = 0.0;
    for (int n = 0; n < steps; ++n) {
        q = vtvl::core::rk4_step(f, n * dt, q, dt);
        max_norm_drift = std::max(max_norm_drift, std::abs(vtvl::core::norm(q) - 1.0));
        q = vtvl::core::normalized(q);
    }
    const double t_end = steps * dt;
    const Quaternion exact = q0 * vtvl::core::from_rotation_vector(t_end * omega_B);
    const double err = vtvl::core::angle_between(q, exact);

    EXPECT_LT(err, 1e-10) << "V-05 angle error [rad] = " << err;
    EXPECT_LT(max_norm_drift, 1e-12) << "max |q| drift per step = " << max_norm_drift;
}
