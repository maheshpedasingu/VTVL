// ephemeris.hpp - tabulated JPL ephemeris for gravity level G3 (Phase 14; decisions F2, F3).
//
// Reads a vector table written by JPL Horizons (CSV vectors, VEC_TABLE=2: position and
// velocity; ICRF; TDB; km and km/s) of one body relative to the Earth's centre, as vendored in
// data/ephemeris/ with its SHA-256 recorded (F3). The header is checked: Horizons as the
// source, a DE ephemeris named, centre Earth (399), frame ICRF, TDB, KM-S, geometric states;
// every data line must carry the Julian date, the calendar date and six numbers. Times come from
// the calendar column (exact to 0.1 ms as printed); the Julian date, printed to 9 decimals, must
// agree with it to 1 ms.
// The body's GM is taken from the header's body data when present.
//
// Between tabulated epochs the state is a cubic Hermite interpolation of position with its
// velocity (continuous position and velocity; the velocity is the derivative of the position
// polynomial). Interpolation error for the Moon at a 2 h step is of order 0.1 m and is measured
// by a test (leave-one-out); for the Sun at 12 h it is far below the Sun's effect on any orbit
// here. Outside the tabulated span the ephemeris throws: there is no extrapolation.
#pragma once

#include <string>
#include <vector>

#include "orbit/elements.hpp"

namespace vtvl::orbit {

class Ephemeris {
public:
    // Throws std::runtime_error naming the problem if the file is unreadable or its header or
    // data do not match what is expected.
    static Ephemeris load(const std::string& path);
    // For tests: build from records directly (times in TDB seconds since J2000, SI units).
    static Ephemeris from_records(std::vector<double> t, std::vector<State> s, std::string target, double gm);

    [[nodiscard]] State state(double tdb_s) const;
    [[nodiscard]] core::Vec3 position(double tdb_s) const { return state(tdb_s).r; }

    [[nodiscard]] double start() const { return t_.front(); }
    [[nodiscard]] double end() const { return t_.back(); }
    [[nodiscard]] double step() const { return step_; }
    [[nodiscard]] std::size_t size() const { return t_.size(); }
    [[nodiscard]] double gm() const { return gm_; }                     // m^3/s^2 (0 if not given)
    [[nodiscard]] const std::string& target() const { return target_; }
    [[nodiscard]] const std::string& source() const { return source_; }  // e.g. "DE441"
    [[nodiscard]] double time_of(std::size_t i) const { return t_[i]; }
    [[nodiscard]] const State& record(std::size_t i) const { return s_[i]; }

private:
    std::vector<double> t_;   // TDB seconds since J2000, uniform step
    std::vector<State> s_;    // metres, metres per second
    double step_{0.0};
    double gm_{0.0};
    std::string target_;
    std::string source_;
};

}  // namespace vtvl::orbit
