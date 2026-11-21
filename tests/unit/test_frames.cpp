// Unit tests for core/frames.hpp, including verification case V-06.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "core/frames.hpp"
#include "unit/test_support.hpp"

using vtvl::core::Quaternion;
using vtvl::core::Vec3;
using vtvl::test::max_abs_diff;

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;
}  // namespace

// ---- Verification case V-06: frame round trips -----------------------------
// Every transform followed by its inverse must return the input within 1e-12.

TEST(VerificationV06, BodyToLocalAndBackReturnsInput) {
    vtvl::test::RandomInputs rnd(30);
    for (int n = 0; n < 10000; ++n) {
        const Quaternion q_LB = rnd.rotation();
        const Vec3 v_B = rnd.vec(-1e3, 1e3);
        const Vec3 back = vtvl::core::inverse_rotate(q_LB, vtvl::core::rotate(q_LB, v_B));
        EXPECT_LT(max_abs_diff(back, v_B), 1e-12 * 1e3);
    }
}

TEST(VerificationV06, RotationPreservesLength) {
    vtvl::test::RandomInputs rnd(31);
    for (int n = 0; n < 10000; ++n) {
        const Quaternion q_LB = rnd.rotation();
        const Vec3 v = rnd.vec(-1e3, 1e3);
        EXPECT_NEAR(vtvl::core::norm(vtvl::core::rotate(q_LB, v)), vtvl::core::norm(v), 1e-12 * 1e3);
    }
}

TEST(VerificationV06, Euler321RoundTripAwayFromGimbalLock) {
    vtvl::test::RandomInputs rnd(32);
    for (int n = 0; n < 10000; ++n) {
        const vtvl::core::EulerAngles321 e{rnd.uniform(-kPi, kPi), rnd.uniform(-89.0 * kDeg, 89.0 * kDeg),
                                           rnd.uniform(-kPi, kPi)};
        const Quaternion q = vtvl::core::from_euler_321(e);
        const vtvl::core::EulerAngles321 back = vtvl::core::to_euler_321(q);
        // Compare as rotations, which sidesteps +pi / -pi wrap-around.
        EXPECT_LT(vtvl::core::angle_between(vtvl::core::from_euler_321(back), q), 1e-12);
    }
}

// ---- Display angles for an upright vehicle ---------------------------------

TEST(Frames, TiltIsZeroWhenUprightAndNinetyWhenHorizontal) {
    const Quaternion upright = vtvl::core::from_axis_angle(vtvl::core::kYHat, -kPi / 2.0);
    EXPECT_NEAR(vtvl::core::tilt_from_vertical(upright), 0.0, 1e-15);
    EXPECT_NEAR(vtvl::core::tilt_from_vertical(Quaternion::identity()), kPi / 2.0, 1e-15);
}

TEST(Frames, TiltOfFiveDegreesTowardNorth) {
    // Upright, then lean 5 deg so the nose moves toward North (+y_L):
    // rotation about local -x (East axis, right-hand rule).
    const Quaternion upright = vtvl::core::from_axis_angle(vtvl::core::kYHat, -kPi / 2.0);
    const Quaternion lean = vtvl::core::from_axis_angle(-vtvl::core::kXHat, 5.0 * kDeg);
    const Quaternion q_LB = lean * upright;  // lean applied in the local frame
    EXPECT_NEAR(vtvl::core::tilt_from_vertical(q_LB), 5.0 * kDeg, 1e-14);
    EXPECT_NEAR(vtvl::core::tilt_azimuth(q_LB), 90.0 * kDeg, 1e-12);
}

TEST(Frames, Euler321AtGimbalLockIsFiniteAndReproducesAttitude) {
    // Upright vehicle = pitch +90 deg in the 3-2-1 sequence: the singular case.
    for (const double yaw : {0.0, 0.7, -2.0}) {
        const Quaternion q = vtvl::core::from_euler_321({yaw, kPi / 2.0, 0.0});
        const vtvl::core::EulerAngles321 e = vtvl::core::to_euler_321(q);
        EXPECT_TRUE(std::isfinite(e.yaw) && std::isfinite(e.pitch) && std::isfinite(e.roll));
        EXPECT_LT(vtvl::core::angle_between(vtvl::core::from_euler_321(e), q), 1e-7);
    }
}
