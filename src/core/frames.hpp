// frames.hpp - frame helpers and DISPLAY-ONLY attitude angles.
//
// Frame register (full version in docs/MATHEMATICAL_MODEL.md):
//   L  local inertial: origin at pad centre, x East, y North, z Up (ENU). Flat,
//      non-rotating for V1 (decision D2).
//   B  body: origin at the vehicle CoM; x_b along the vehicle axis toward the nose.
//
// IMPORTANT: the vehicle stands with x_b pointing UP (along z_L). In the common
// yaw-pitch-roll (3-2-1) Euler sequence that attitude is pitch = +90 deg, which is
// exactly the gimbal-lock singularity of that sequence. So for a VTVL rocket the
// 3-2-1 angles are useless near the nominal attitude. This file therefore gives
// "tilt" angles measured from the vertical, which are well defined at upright,
// and keeps the 3-2-1 angles only for completeness, with the singularity handled.
// Attitude is never propagated in any angle form; only the quaternion is.
#pragma once

#include <algorithm>
#include <cmath>

#include "core/quaternion.hpp"
#include "core/vec3.hpp"

namespace vtvl::core {

inline constexpr Vec3 kXHat{1.0, 0.0, 0.0};
inline constexpr Vec3 kYHat{0.0, 1.0, 0.0};
inline constexpr Vec3 kZHat{0.0, 0.0, 1.0};

// Tilt of the vehicle axis from local vertical [rad], in [0, pi]. 0 = upright.
// atan2(|a x b|, a.b) is accurate for every angle, unlike acos(a.b) near 0 and pi.
[[nodiscard]] inline double tilt_from_vertical(const Quaternion& q_LB) {
    const Vec3 axis_L = rotate(q_LB, kXHat);
    return std::atan2(norm(cross(axis_L, kZHat)), dot(axis_L, kZHat));
}

// Direction the nose leans toward, measured in the horizontal plane from East (x_L)
// toward North (y_L) [rad], in (-pi, pi]. Undefined when upright; returns 0 there.
[[nodiscard]] inline double tilt_azimuth(const Quaternion& q_LB) {
    const Vec3 axis_L = rotate(q_LB, kXHat);
    if (std::hypot(axis_L.x, axis_L.y) < 1e-12) {
        return 0.0;
    }
    return std::atan2(axis_L.y, axis_L.x);
}

struct EulerAngles321 {
    double yaw{0.0};    // psi,   rotation about z [rad]
    double pitch{0.0};  // theta, rotation about y [rad], in [-pi/2, pi/2]
    double roll{0.0};   // phi,   rotation about x [rad]
};

// 3-2-1 (yaw, pitch, roll) angles such that R(q_LB) = Rz(yaw) Ry(pitch) Rx(roll).
// DISPLAY ONLY. At pitch = +/-90 deg yaw and roll are not separately defined;
// this function then reports roll = 0 and puts the whole rotation into yaw.
[[nodiscard]] inline EulerAngles321 to_euler_321(const Quaternion& q_in) {
    const Quaternion q = normalized(q_in);
    EulerAngles321 e;
    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    e.pitch = std::asin(sinp);
    if (std::abs(sinp) > 1.0 - 1e-12) {  // gimbal lock
        // At lock only one combination of yaw and roll is defined. Set roll = 0 and
        // read yaw from the rotation matrix: with roll = 0, R01 = -sin(yaw) and
        // R11 = cos(yaw), i.e. yaw = atan2(2(wz - xy), 1 - 2(x^2 + z^2)).
        e.roll = 0.0;
        e.yaw = std::atan2(2.0 * (q.w * q.z - q.x * q.y), 1.0 - 2.0 * (q.x * q.x + q.z * q.z));
        return e;
    }
    e.roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    e.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return e;
}

// Inverse of to_euler_321 away from the singularity.
[[nodiscard]] inline Quaternion from_euler_321(const EulerAngles321& e) {
    return from_axis_angle(kZHat, e.yaw) * from_axis_angle(kYHat, e.pitch) * from_axis_angle(kXHat, e.roll);
}

}  // namespace vtvl::core
