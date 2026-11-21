// Unit tests for core/vec3.hpp. Each test checks an identity that follows from
// the definitions, so a passing test means the code matches the mathematics.
#include <gtest/gtest.h>

#include <cmath>

#include "core/vec3.hpp"
#include "unit/test_support.hpp"

using vtvl::core::Vec3;

TEST(Vec3, CrossOfBasisVectorsIsRightHanded) {
    const Vec3 z = vtvl::core::cross({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
    EXPECT_NEAR(z.x, 0.0, 0.0);
    EXPECT_NEAR(z.y, 0.0, 0.0);
    EXPECT_NEAR(z.z, 1.0, 0.0);
}

TEST(Vec3, CrossIsPerpendicularToBothInputs) {
    vtvl::test::RandomInputs rnd(1);
    for (int i = 0; i < 1000; ++i) {
        const Vec3 a = rnd.vec();
        const Vec3 b = rnd.vec();
        const Vec3 c = vtvl::core::cross(a, b);
        // |a.(a x b)| is zero in exact arithmetic; allow round-off scaled to size.
        const double scale = vtvl::core::norm(a) * vtvl::core::norm(a) * vtvl::core::norm(b);
        EXPECT_NEAR(vtvl::core::dot(a, c), 0.0, 1e-14 * scale);
        EXPECT_NEAR(vtvl::core::dot(b, c), 0.0, 1e-14 * scale);
    }
}

TEST(Vec3, LagrangeIdentity) {
    // |a x b|^2 = |a|^2 |b|^2 - (a.b)^2
    vtvl::test::RandomInputs rnd(2);
    for (int i = 0; i < 1000; ++i) {
        const Vec3 a = rnd.vec();
        const Vec3 b = rnd.vec();
        const double lhs = vtvl::core::norm_squared(vtvl::core::cross(a, b));
        const double ab = vtvl::core::dot(a, b);
        const double rhs = vtvl::core::norm_squared(a) * vtvl::core::norm_squared(b) - ab * ab;
        EXPECT_NEAR(lhs, rhs, 1e-12 * vtvl::core::norm_squared(a) * vtvl::core::norm_squared(b));
    }
}

TEST(Vec3, NormalizedHasUnitLength) {
    vtvl::test::RandomInputs rnd(3);
    for (int i = 0; i < 1000; ++i) {
        EXPECT_NEAR(vtvl::core::norm(vtvl::core::normalized(rnd.vec())), 1.0, 1e-15);
    }
}

TEST(Vec3, NormDoesNotOverflowForLargeComponents) {
    // A naive sqrt(x*x + ...) would overflow to infinity here.
    const Vec3 big{1e200, 1e200, 0.0};
    EXPECT_NEAR(vtvl::core::norm(big) / 1e200, std::sqrt(2.0), 1e-15);
}
