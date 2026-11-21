// Helpers shared by unit tests: tolerance comparisons and reproducible random inputs.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>

#include "core/mat3.hpp"
#include "core/quaternion.hpp"
#include "core/vec3.hpp"

namespace vtvl::test {

// Largest absolute component difference between two vectors.
inline double max_abs_diff(const core::Vec3& a, const core::Vec3& b) {
    const core::Vec3 d = a - b;
    return std::max({std::abs(d.x), std::abs(d.y), std::abs(d.z)});
}

inline double max_abs_diff(const core::Mat3& a, const core::Mat3& b) {
    double worst = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            worst = std::max(worst, std::abs(a.m[i][j] - b.m[i][j]));
        }
    }
    return worst;
}

// Fixed-seed generator so a failing test fails the same way every run.
// (std distributions are not guaranteed identical across standard libraries;
// that is acceptable here because any valid input must pass.)
class RandomInputs {
public:
    explicit RandomInputs(unsigned long long seed) : gen_(seed) {}

    double uniform(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(gen_); }

    core::Vec3 vec(double lo = -10.0, double hi = 10.0) { return {uniform(lo, hi), uniform(lo, hi), uniform(lo, hi)}; }

    // Uniformly distributed random rotation (normalised 4D Gaussian sample).
    core::Quaternion rotation() {
        std::normal_distribution<double> n(0.0, 1.0);
        return core::normalized(core::Quaternion{n(gen_), n(gen_), n(gen_), n(gen_)});
    }

private:
    std::mt19937_64 gen_;
};

}  // namespace vtvl::test
