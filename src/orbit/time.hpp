// time.hpp - time scales for the orbital module (Phase 12c; decision F4).
//
// Mission time is TT seconds since J2000.0 (2000-01-01 12:00:00 TT, JD 2451545.0 TT), held in a
// double: about 1e-7 s resolution over the coming century. Conversions:
//   TAI = UTC + (TAI - UTC)       leap-second table, IERS Bulletin C via IANA leap-seconds.list
//   TT  = TAI + 32.184 s          (definition)
//   TDB = TT + periodic terms of about 1.7 ms amplitude, neglected here: the analytic Moon (G2)
//         moves about 2 m in that time, far below its own error. Recorded, to be added with the
//         JPL ephemeris (F3).
// UTC is for display and input only. The leap-second table is valid from 1972-01-01 to the
// expiry of the list it was copied from (2027-06-28); outside it the conversion throws unless
// extrapolation is asked for (then the last value, 37 s, is held).
// Earth rotation angle (IERS 2003 / Astronomical Almanac constants):
//   ERA = 2 pi (0.7790572732640 + 1.00273781191135448 Du),  Du = UT1 days since J2000.0 UT1,
// with UT1 approximated by UTC (|UT1 - UTC| < 0.9 s, so ERA within 0.004 deg).
#pragma once

#include <string>

namespace vtvl::orbit::timescale {

inline constexpr double kTtMinusTai = 32.184;

struct UtcDate {
    int year{2000};
    int month{1};
    int day{1};
    int hour{0};
    int minute{0};
    double second{0.0};  // 0 <= second < 61 (60.x only inside a leap second)
};

// Days from 2000-01-01 to the given proleptic Gregorian date (negative before).
[[nodiscard]] long days_from_2000(int year, int month, int day);

// TAI - UTC in seconds on the given UTC date. Throws std::out_of_range before 1972 and after the
// table's expiry, unless allow_extrapolation.
[[nodiscard]] int tai_minus_utc(int year, int month, int day, bool allow_extrapolation = false);

[[nodiscard]] double tt_from_utc(const UtcDate& utc, bool allow_extrapolation = false);
[[nodiscard]] UtcDate utc_from_tt(double tt_seconds, bool allow_extrapolation = false);
[[nodiscard]] std::string format_utc(const UtcDate& utc);  // "YYYY-MM-DDThh:mm:ss.sssZ"

// TDB seconds since J2000 from TT seconds since J2000 (identity at this fidelity; see above).
[[nodiscard]] inline double tdb_from_tt(double tt_seconds) { return tt_seconds; }

// Earth rotation angle [rad, 0..2 pi) at a UTC instant, using UT1 = UTC.
[[nodiscard]] double earth_rotation_angle(const UtcDate& utc);

}  // namespace vtvl::orbit::timescale
