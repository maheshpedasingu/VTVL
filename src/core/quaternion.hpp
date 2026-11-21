// quaternion.hpp - unit quaternions for 3D attitude.
//
// CONVENTION (fixed for the whole project; see docs/MATHEMATICAL_MODEL.md):
//   * Hamilton algebra: i*i = j*j = k*k = i*j*k = -1, so i*j = +k.
//   * Scalar first: q = [w, x, y, z] = w + x i + y j + z k.
//   * q_LB is the attitude of frame B relative to frame L. It maps body-frame
//     coordinates into local-frame coordinates:
//         v_L = R(q_LB) v_B = q_LB (x) [0, v_B] (x) conj(q_LB)
//   * Kinematics with body-frame angular rate omega_B (rad/s):
//         d/dt q_LB = 0.5 * q_LB (x) [0, omega_B]
//
// Why this matters: the "JPL" convention uses the opposite product order and
// scalar-last storage. Mixing the two gives rotations in the wrong direction
// with no error message. Every function here follows the one convention above,
// and tests/unit/test_quaternion.cpp pins it down with hand-checked cases.
#pragma once

#include <algorithm>
#include <cmath>

#include "core/mat3.hpp"
#include "core/vec3.hpp"

namespace vtvl::core {

struct Quaternion {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};

    [[nodiscard]] static constexpr Quaternion identity() { return {1.0, 0.0, 0.0, 0.0}; }

    // Pure quaternion [0, v] used to embed a vector.
    [[nodiscard]] static constexpr Quaternion pure(const Vec3& v) { return {0.0, v.x, v.y, v.z}; }

    [[nodiscard]] constexpr Vec3 vec() const { return {x, y, z}; }
};

// --- Algebra needed by the numerical integrator (q + dq, s * q) -------------
[[nodiscard]] constexpr Quaternion operator+(const Quaternion& a, const Quaternion& b) {
    return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z};
}
[[nodiscard]] constexpr Quaternion operator*(double s, const Quaternion& a) {
    return {s * a.w, s * a.x, s * a.y, s * a.z};
}
[[nodiscard]] constexpr Quaternion operator-(const Quaternion& a) { return {-a.w, -a.x, -a.y, -a.z}; }

// Hamilton product:
//   (w1, v1)(x)(w2, v2) = (w1 w2 - v1.v2,  w1 v2 + w2 v1 + v1 x v2)
[[nodiscard]] constexpr Quaternion operator*(const Quaternion& a, const Quaternion& b) {
    const Vec3 va = a.vec();
    const Vec3 vb = b.vec();
    const Vec3 v = a.w * vb + b.w * va + cross(va, vb);
    return {a.w * b.w - dot(va, vb), v.x, v.y, v.z};
}

[[nodiscard]] constexpr Quaternion conjugate(const Quaternion& q) { return {q.w, -q.x, -q.y, -q.z}; }

[[nodiscard]] constexpr double norm_squared(const Quaternion& q) {
    return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
}

[[nodiscard]] inline double norm(const Quaternion& q) { return std::sqrt(norm_squared(q)); }

// Projects back onto the unit sphere. Numerical integration slowly lets |q|
// drift away from 1; requirement DYN-02 renormalises after every step and logs
// the drift. Precondition: |q| > 0.
[[nodiscard]] inline Quaternion normalized(const Quaternion& q) { return (1.0 / norm(q)) * q; }

// Rotation by `angle` [rad] about unit vector `axis` (right-hand rule).
// Precondition: |axis| == 1.
[[nodiscard]] inline Quaternion from_axis_angle(const Vec3& axis, double angle) {
    const double h = 0.5 * angle;
    const double s = std::sin(h);
    return {std::cos(h), s * axis.x, s * axis.y, s * axis.z};
}

// Exponential map: rotation vector phi (axis * angle, rad) -> unit quaternion.
// For tiny angles sin(theta/2)/theta loses precision, so a Taylor series is used:
//   sin(t/2)/t = 1/2 - t^2/48 + t^4/3840 - ...
[[nodiscard]] inline Quaternion from_rotation_vector(const Vec3& phi) {
    const double theta = norm(phi);
    double k = 0.0;  // k = sin(theta/2) / theta
    if (theta < 1e-4) {
        const double t2 = theta * theta;
        k = 0.5 - t2 / 48.0 + t2 * t2 / 3840.0;
    } else {
        k = std::sin(0.5 * theta) / theta;
    }
    return {std::cos(0.5 * theta), k * phi.x, k * phi.y, k * phi.z};
}

// Logarithm map: unit quaternion -> rotation vector, angle in [0, pi].
// q and -q are the same rotation ("double cover"), so w is made non-negative first.
// atan2 is used instead of acos(w) because acos is inaccurate when w is near 1.
[[nodiscard]] inline Vec3 to_rotation_vector(const Quaternion& q_in) {
    const Quaternion q = (q_in.w < 0.0) ? -q_in : q_in;
    const Vec3 v = q.vec();
    const double s = norm(v);
    if (s < 1e-12) {
        return 2.0 * v;  // small-angle limit: theta ~ 2|v|, direction v/|v|
    }
    const double theta = 2.0 * std::atan2(s, q.w);
    return (theta / s) * v;
}

// Rotation angle [rad] between two attitudes, in [0, pi]. Used by tests and,
// later, by the attitude-error metrics (requirement LND-05: tilt).
[[nodiscard]] inline double angle_between(const Quaternion& a, const Quaternion& b) {
    return norm(to_rotation_vector(conjugate(a) * b));
}

// Direction cosine matrix R(q) with v_L = R v_B for q = q_LB (unit quaternion).
[[nodiscard]] constexpr Mat3 to_rotation_matrix(const Quaternion& q) {
    const double ww = q.w * q.w, xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return Mat3::from_rows({ww + xx - yy - zz, 2.0 * (xy - wz), 2.0 * (xz + wy)},
                           {2.0 * (xy + wz), ww - xx + yy - zz, 2.0 * (yz - wx)},
                           {2.0 * (xz - wy), 2.0 * (yz + wx), ww - xx - yy + zz});
}

// Inverse of to_rotation_matrix (Shepperd's method): picks the largest of
// w, x, y, z to divide by, which keeps the result accurate for every rotation.
// Precondition: R is a proper rotation matrix (orthonormal, det = +1).
[[nodiscard]] inline Quaternion from_rotation_matrix(const Mat3& r) {
    const auto& m = r.m;
    const double tr = m[0][0] + m[1][1] + m[2][2];
    Quaternion q;
    if (tr >= std::max({m[0][0], m[1][1], m[2][2]})) {
        const double s = 2.0 * std::sqrt(1.0 + tr);  // s = 4w
        q = {0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s};
    } else if (m[0][0] >= m[1][1] && m[0][0] >= m[2][2]) {
        const double s = 2.0 * std::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]);  // s = 4x
        q = {(m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s};
    } else if (m[1][1] >= m[2][2]) {
        const double s = 2.0 * std::sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]);  // s = 4y
        q = {(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]);  // s = 4z
        q = {(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s};
    }
    return normalized(q);
}

// Rotate a body-frame vector into the local frame: v_L = R(q_LB) v_B.
[[nodiscard]] constexpr Vec3 rotate(const Quaternion& q_LB, const Vec3& v_B) {
    return to_rotation_matrix(q_LB) * v_B;
}

// Rotate a local-frame vector into the body frame: v_B = R(q_LB)^T v_L.
[[nodiscard]] constexpr Vec3 inverse_rotate(const Quaternion& q_LB, const Vec3& v_L) {
    return transpose(to_rotation_matrix(q_LB)) * v_L;
}

// Attitude kinematics (model M-3): d/dt q_LB = 0.5 * q_LB (x) [0, omega_B].
[[nodiscard]] constexpr Quaternion quaternion_derivative(const Quaternion& q_LB, const Vec3& omega_B) {
    return 0.5 * (q_LB * Quaternion::pure(omega_B));
}

}  // namespace vtvl::core
