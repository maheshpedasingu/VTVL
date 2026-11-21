// mat3.hpp - 3x3 matrix of doubles, row-major.
//
// Used for rotation matrices (direction cosine matrices) and inertia tensors.
// m[i][j] is row i, column j. Multiplying a matrix by a column vector:
//   (M v)_i = sum_j m[i][j] * v_j
#pragma once

#include <array>
#include <cstddef>

#include "core/vec3.hpp"

namespace vtvl::core {

struct Mat3 {
    std::array<std::array<double, 3>, 3> m{};

    [[nodiscard]] static constexpr Mat3 identity() {
        Mat3 r;
        r.m[0][0] = 1.0;
        r.m[1][1] = 1.0;
        r.m[2][2] = 1.0;
        return r;
    }

    // Build from three row vectors.
    [[nodiscard]] static constexpr Mat3 from_rows(const Vec3& r0, const Vec3& r1, const Vec3& r2) {
        Mat3 r;
        r.m[0] = {r0.x, r0.y, r0.z};
        r.m[1] = {r1.x, r1.y, r1.z};
        r.m[2] = {r2.x, r2.y, r2.z};
        return r;
    }

    // Diagonal matrix, e.g. a principal-axis inertia tensor diag(Jxx, Jyy, Jzz).
    [[nodiscard]] static constexpr Mat3 diagonal(double a, double b, double c) {
        Mat3 r;
        r.m[0][0] = a;
        r.m[1][1] = b;
        r.m[2][2] = c;
        return r;
    }
};

[[nodiscard]] constexpr Vec3 operator*(const Mat3& a, const Vec3& v) {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
            a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}

[[nodiscard]] constexpr Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            double s = 0.0;
            for (std::size_t k = 0; k < 3; ++k) {
                s += a.m[i][k] * b.m[k][j];
            }
            r.m[i][j] = s;
        }
    }
    return r;
}

[[nodiscard]] constexpr Mat3 operator+(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            r.m[i][j] = a.m[i][j] + b.m[i][j];
        }
    }
    return r;
}

[[nodiscard]] constexpr Mat3 operator*(double s, const Mat3& a) {
    Mat3 r;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            r.m[i][j] = s * a.m[i][j];
        }
    }
    return r;
}

[[nodiscard]] constexpr Mat3 transpose(const Mat3& a) {
    Mat3 r;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            r.m[i][j] = a.m[j][i];
        }
    }
    return r;
}

// Determinant by cofactor expansion along the first row.
// A proper rotation matrix has determinant +1 (a reflection would give -1).
[[nodiscard]] constexpr double determinant(const Mat3& a) {
    const auto& m = a.m;
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

// Skew-symmetric (cross-product) matrix: skew(a) * b == cross(a, b).
// It appears in rotational dynamics and in the EKF Jacobians later.
[[nodiscard]] constexpr Mat3 skew(const Vec3& a) {
    return Mat3::from_rows({0.0, -a.z, a.y}, {a.z, 0.0, -a.x}, {-a.y, a.x, 0.0});
}

}  // namespace vtvl::core
