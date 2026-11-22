// matrix.hpp - small fixed-size dense matrices for the navigation filter.
//
// Row-major, sizes known at compile time (no heap allocation, no dependencies).
// Only what the error-state EKF needs: arithmetic, transpose, blocks, a
// Cholesky factorisation for symmetric positive-definite matrices (innovation
// covariance, NEES), and a Gauss-Jordan inverse with partial pivoting for the
// state-transition products used in delayed-measurement updates.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include "core/mat3.hpp"
#include "core/vec3.hpp"

namespace vtvl::core {

template <std::size_t R, std::size_t C>
struct Matrix {
    std::array<double, R * C> a{};

    [[nodiscard]] double& operator()(std::size_t i, std::size_t j) { return a[i * C + j]; }
    [[nodiscard]] double operator()(std::size_t i, std::size_t j) const { return a[i * C + j]; }

    [[nodiscard]] static Matrix zero() { return {}; }
    [[nodiscard]] static Matrix identity() {
        static_assert(R == C, "identity needs a square matrix");
        Matrix m;
        for (std::size_t i = 0; i < R; ++i) {
            m(i, i) = 1.0;
        }
        return m;
    }

    // 3x3 block at (row, col): read and write, for Mat3 interop.
    [[nodiscard]] Mat3 block3(std::size_t r0, std::size_t c0) const {
        Mat3 out;
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                out.m[i][j] = (*this)(r0 + i, c0 + j);
            }
        }
        return out;
    }
    void set_block3(std::size_t r0, std::size_t c0, const Mat3& b) {
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                (*this)(r0 + i, c0 + j) = b.m[i][j];
            }
        }
    }
    [[nodiscard]] Vec3 segment3(std::size_t r0) const {
        static_assert(C == 1, "segment3 needs a column vector");
        return {a[r0], a[r0 + 1], a[r0 + 2]};
    }
    void set_segment3(std::size_t r0, const Vec3& v) {
        static_assert(C == 1, "set_segment3 needs a column vector");
        a[r0] = v.x;
        a[r0 + 1] = v.y;
        a[r0 + 2] = v.z;
    }
};

template <std::size_t N>
using Vector = Matrix<N, 1>;

template <std::size_t R, std::size_t C>
[[nodiscard]] Matrix<R, C> operator+(const Matrix<R, C>& x, const Matrix<R, C>& y) {
    Matrix<R, C> out;
    for (std::size_t k = 0; k < R * C; ++k) {
        out.a[k] = x.a[k] + y.a[k];
    }
    return out;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] Matrix<R, C> operator-(const Matrix<R, C>& x, const Matrix<R, C>& y) {
    Matrix<R, C> out;
    for (std::size_t k = 0; k < R * C; ++k) {
        out.a[k] = x.a[k] - y.a[k];
    }
    return out;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] Matrix<R, C> operator*(double s, const Matrix<R, C>& x) {
    Matrix<R, C> out;
    for (std::size_t k = 0; k < R * C; ++k) {
        out.a[k] = s * x.a[k];
    }
    return out;
}

template <std::size_t R, std::size_t K, std::size_t C>
[[nodiscard]] Matrix<R, C> operator*(const Matrix<R, K>& x, const Matrix<K, C>& y) {
    Matrix<R, C> out;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t k = 0; k < K; ++k) {
            const double xik = x(i, k);
            if (xik == 0.0) {
                continue;  // the filter matrices are sparse; this halves the cost
            }
            for (std::size_t j = 0; j < C; ++j) {
                out(i, j) += xik * y(k, j);
            }
        }
    }
    return out;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] Matrix<C, R> transpose(const Matrix<R, C>& x) {
    Matrix<C, R> out;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            out(j, i) = x(i, j);
        }
    }
    return out;
}

// (P + P^T) / 2: removes round-off asymmetry after covariance updates.
template <std::size_t N>
[[nodiscard]] Matrix<N, N> symmetrized(const Matrix<N, N>& p) {
    Matrix<N, N> out;
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j < N; ++j) {
            out(i, j) = 0.5 * (p(i, j) + p(j, i));
        }
    }
    return out;
}

// Cholesky factor L (lower triangular, A = L L^T). Returns false if A is not
// symmetric positive definite (to working precision).
template <std::size_t N>
[[nodiscard]] bool cholesky(const Matrix<N, N>& a, Matrix<N, N>& l) {
    l = Matrix<N, N>::zero();
    for (std::size_t j = 0; j < N; ++j) {
        double d = a(j, j);
        for (std::size_t k = 0; k < j; ++k) {
            d -= l(j, k) * l(j, k);
        }
        if (!(d > 0.0)) {
            return false;
        }
        l(j, j) = std::sqrt(d);
        for (std::size_t i = j + 1; i < N; ++i) {
            double s = a(i, j);
            for (std::size_t k = 0; k < j; ++k) {
                s -= l(i, k) * l(j, k);
            }
            l(i, j) = s / l(j, j);
        }
    }
    return true;
}

// Solves A X = B for symmetric positive-definite A by Cholesky. Throws if A is not SPD.
template <std::size_t N, std::size_t M>
[[nodiscard]] Matrix<N, M> spd_solve(const Matrix<N, N>& a, const Matrix<N, M>& b) {
    Matrix<N, N> l;
    if (!cholesky(a, l)) {
        throw std::runtime_error("spd_solve: matrix is not symmetric positive definite");
    }
    Matrix<N, M> x = b;
    for (std::size_t c = 0; c < M; ++c) {
        for (std::size_t i = 0; i < N; ++i) {  // forward: L y = b
            double s = x(i, c);
            for (std::size_t k = 0; k < i; ++k) {
                s -= l(i, k) * x(k, c);
            }
            x(i, c) = s / l(i, i);
        }
        for (std::size_t ii = N; ii-- > 0;) {  // back: L^T x = y
            double s = x(ii, c);
            for (std::size_t k = ii + 1; k < N; ++k) {
                s -= l(k, ii) * x(k, c);
            }
            x(ii, c) = s / l(ii, ii);
        }
    }
    return x;
}

// x^T A^-1 x for SPD A (normalised squared error: NIS, NEES).
template <std::size_t N>
[[nodiscard]] double mahalanobis_squared(const Matrix<N, N>& a, const Vector<N>& x) {
    const Vector<N> y = spd_solve(a, x);
    double s = 0.0;
    for (std::size_t i = 0; i < N; ++i) {
        s += x.a[i] * y.a[i];
    }
    return s;
}

// General inverse by Gauss-Jordan elimination with partial pivoting. Throws if
// the matrix is singular to working precision.
template <std::size_t N>
[[nodiscard]] Matrix<N, N> inverse(Matrix<N, N> a) {
    Matrix<N, N> inv = Matrix<N, N>::identity();
    for (std::size_t c = 0; c < N; ++c) {
        std::size_t piv = c;
        for (std::size_t r = c + 1; r < N; ++r) {
            if (std::abs(a(r, c)) > std::abs(a(piv, c))) {
                piv = r;
            }
        }
        if (a(piv, c) == 0.0) {
            throw std::runtime_error("inverse: singular matrix");
        }
        if (piv != c) {
            for (std::size_t j = 0; j < N; ++j) {
                std::swap(a(c, j), a(piv, j));
                std::swap(inv(c, j), inv(piv, j));
            }
        }
        const double d = a(c, c);
        for (std::size_t j = 0; j < N; ++j) {
            a(c, j) /= d;
            inv(c, j) /= d;
        }
        for (std::size_t r = 0; r < N; ++r) {
            if (r == c || a(r, c) == 0.0) {
                continue;
            }
            const double f = a(r, c);
            for (std::size_t j = 0; j < N; ++j) {
                a(r, j) -= f * a(c, j);
                inv(r, j) -= f * inv(c, j);
            }
        }
    }
    return inv;
}

}  // namespace vtvl::core
