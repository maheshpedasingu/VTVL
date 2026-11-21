// Unit tests for core/mat3.hpp.
#include <gtest/gtest.h>

#include <cmath>

#include "core/mat3.hpp"
#include "unit/test_support.hpp"

using vtvl::core::Mat3;
using vtvl::core::Vec3;

TEST(Mat3, IdentityLeavesVectorsUnchanged) {
    const Vec3 v{1.5, -2.0, 3.25};
    EXPECT_NEAR(vtvl::test::max_abs_diff(Mat3::identity() * v, v), 0.0, 0.0);
}

TEST(Mat3, SkewMatrixReproducesCrossProduct) {
    vtvl::test::RandomInputs rnd(10);
    for (int i = 0; i < 1000; ++i) {
        const Vec3 a = rnd.vec();
        const Vec3 b = rnd.vec();
        EXPECT_NEAR(vtvl::test::max_abs_diff(vtvl::core::skew(a) * b, vtvl::core::cross(a, b)), 0.0, 1e-13);
    }
}

TEST(Mat3, TransposeOfProductReversesOrder) {
    // (A B)^T = B^T A^T
    vtvl::test::RandomInputs rnd(11);
    for (int i = 0; i < 200; ++i) {
        const Mat3 a = Mat3::from_rows(rnd.vec(), rnd.vec(), rnd.vec());
        const Mat3 b = Mat3::from_rows(rnd.vec(), rnd.vec(), rnd.vec());
        const Mat3 lhs = vtvl::core::transpose(a * b);
        const Mat3 rhs = vtvl::core::transpose(b) * vtvl::core::transpose(a);
        EXPECT_NEAR(vtvl::test::max_abs_diff(lhs, rhs), 0.0, 1e-12);
    }
}

TEST(Mat3, DeterminantOfProductIsProductOfDeterminants) {
    vtvl::test::RandomInputs rnd(12);
    for (int i = 0; i < 200; ++i) {
        const Mat3 a = Mat3::from_rows(rnd.vec(), rnd.vec(), rnd.vec());
        const Mat3 b = Mat3::from_rows(rnd.vec(), rnd.vec(), rnd.vec());
        const double lhs = vtvl::core::determinant(a * b);
        const double rhs = vtvl::core::determinant(a) * vtvl::core::determinant(b);
        EXPECT_NEAR(lhs, rhs, 1e-9 * (1.0 + std::abs(rhs)));
    }
}

TEST(Mat3, DiagonalInertiaTensorScalesAxes) {
    const Mat3 j = Mat3::diagonal(868.0, 21500.0, 21500.0);  // VTVL-H1 at liftoff [kg m^2]
    const Vec3 h = j * Vec3{0.1, 0.2, -0.3};                  // angular momentum for omega [rad/s]
    EXPECT_NEAR(h.x, 86.8, 1e-12);
    EXPECT_NEAR(h.y, 4300.0, 1e-9);
    EXPECT_NEAR(h.z, -6450.0, 1e-9);
}
