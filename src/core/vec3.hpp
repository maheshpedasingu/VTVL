// vec3.hpp - three-component vector of doubles.
//
// What it is: a plain value type for positions [m], velocities [m/s], forces [N],
// angular rates [rad/s] and so on. It does not know which frame it is in; the
// variable name says that (v_B = velocity in body frame, r_L = position in local
// frame). See docs/MATHEMATICAL_MODEL.md, "Frame register", and DECISIONS P1-02.
//
// Design notes for the learner:
//  * `constexpr` lets the compiler evaluate these at compile time when inputs are
//    constants. It also documents that the functions have no side effects.
//  * `[[nodiscard]]` makes the compiler warn if you call e.g. `normalized(v)` and
//    throw the result away, which is almost always a bug.
//  * Exact `==` on doubles is deliberately NOT provided. Floating-point results
//    must be compared with a tolerance (see tests/unit/test_support.hpp).
#pragma once

#include <cmath>

namespace vtvl::core {

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Vec3& operator+=(const Vec3& o) {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& o) {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }
    constexpr Vec3& operator*=(double s) {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }
};

[[nodiscard]] constexpr Vec3 operator+(Vec3 a, const Vec3& b) { return a += b; }
[[nodiscard]] constexpr Vec3 operator-(Vec3 a, const Vec3& b) { return a -= b; }
[[nodiscard]] constexpr Vec3 operator-(const Vec3& a) { return {-a.x, -a.y, -a.z}; }
[[nodiscard]] constexpr Vec3 operator*(Vec3 a, double s) { return a *= s; }
[[nodiscard]] constexpr Vec3 operator*(double s, Vec3 a) { return a *= s; }
[[nodiscard]] constexpr Vec3 operator/(const Vec3& a, double s) { return {a.x / s, a.y / s, a.z / s}; }

// Scalar (dot) product: a . b = |a||b| cos(angle).
[[nodiscard]] constexpr double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

// Vector (cross) product, right-handed: x_hat cross y_hat = z_hat.
[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

[[nodiscard]] constexpr double norm_squared(const Vec3& a) { return dot(a, a); }

// Euclidean length. std::hypot avoids overflow/underflow for extreme magnitudes.
[[nodiscard]] inline double norm(const Vec3& a) { return std::hypot(a.x, a.y, a.z); }

// Unit vector in the direction of a. Precondition: |a| > 0. A zero vector has no
// direction, so the result would be NaN; callers must handle that case first
// (example: aerodynamic normal direction at zero angle of attack, model M-6).
[[nodiscard]] inline Vec3 normalized(const Vec3& a) { return a / norm(a); }

}  // namespace vtvl::core
