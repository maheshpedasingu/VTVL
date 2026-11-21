// random.hpp - deterministic, portable pseudo-random numbers (requirement NUM-05).
//
// Why not <random>? The C++ standard fixes the ENGINES (e.g. mt19937) but not the
// DISTRIBUTIONS: std::normal_distribution may give different numbers with GCC,
// Clang and MSVC for the same seed. Seeded runs must be reproducible, so every
// step is written out here:
//
//   seeding    SplitMix64 (Steele, Lea & Flood 2014), as recommended by the
//              xoshiro authors for filling the 256-bit state
//   generator  xoshiro256** 1.0 (Blackman & Vigna, public-domain reference code,
//              prng.di.unimi.it)
//   uniform    top 53 bits -> [0, 1) with spacing 2^-53
//   normal     Box-Muller, one value per call (the second is discarded so that
//              the stream position never depends on call history)
//
// Independent streams: Rng(seed, stream_id) mixes the stream id into the seed,
// so each sensor gets its own sequence and adding a sensor does not change the
// numbers drawn by the others. python/tests/test_random_crosscheck.py checks the
// first outputs against an independent Python implementation.
//
// Determinism holds for a given build. std::log/std::cos may differ in the last
// bit between C libraries, so normals can differ across platforms at ~1e-16.
#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>

namespace vtvl::core {

[[nodiscard]] constexpr std::uint64_t splitmix64(std::uint64_t& x) {
    std::uint64_t z = (x += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

class Rng {
public:
    Rng(std::uint64_t seed, std::uint64_t stream_id) {
        std::uint64_t x = seed ^ (stream_id * 0xd1342543de82ef95ULL);
        for (auto& w : s_) {
            w = splitmix64(x);
        }
    }

    // xoshiro256** next()
    [[nodiscard]] std::uint64_t next_u64() {
        const std::uint64_t result = rotl(s_[1] * 5ULL, 7) * 9ULL;
        const std::uint64_t t = s_[1] << 17;
        s_[2] ^= s_[0];
        s_[3] ^= s_[1];
        s_[1] ^= s_[2];
        s_[0] ^= s_[3];
        s_[2] ^= t;
        s_[3] = rotl(s_[3], 45);
        return result;
    }

    // Uniform in [0, 1).
    [[nodiscard]] double uniform() { return static_cast<double>(next_u64() >> 11) * 0x1.0p-53; }

    // Standard normal N(0, 1) by Box-Muller. u1 is in (0, 1], so log(u1) is finite.
    [[nodiscard]] double normal() {
        const double u1 = 1.0 - uniform();
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
    }

    [[nodiscard]] double normal(double sigma) { return sigma * normal(); }

private:
    [[nodiscard]] static constexpr std::uint64_t rotl(std::uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }
    std::uint64_t s_[4]{};
};

}  // namespace vtvl::core
