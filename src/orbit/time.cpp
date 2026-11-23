// time.cpp - see time.hpp.
#include "orbit/time.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>

namespace vtvl::orbit::timescale {

namespace {

struct Leap {
    int year, month, value;  // TAI - UTC from the first day of this month
};

// IANA leap-seconds.list (IERS), updated through Bulletin C 72, expires 2027-06-28.
constexpr std::array<Leap, 28> kLeaps{{
    {1972, 1, 10}, {1972, 7, 11}, {1973, 1, 12}, {1974, 1, 13}, {1975, 1, 14}, {1976, 1, 15},
    {1977, 1, 16}, {1978, 1, 17}, {1979, 1, 18}, {1980, 1, 19}, {1981, 7, 20}, {1982, 7, 21},
    {1983, 7, 22}, {1985, 7, 23}, {1988, 1, 24}, {1990, 1, 25}, {1991, 1, 26}, {1992, 7, 27},
    {1993, 7, 28}, {1994, 7, 29}, {1996, 1, 30}, {1997, 7, 31}, {1999, 1, 32}, {2006, 1, 33},
    {2009, 1, 34}, {2012, 7, 35}, {2015, 7, 36}, {2017, 1, 37},
}};
constexpr int kExpiryYear = 2027, kExpiryMonth = 6, kExpiryDay = 28;

bool date_less(int y1, int m1, int d1, int y2, int m2, int d2) {
    if (y1 != y2) return y1 < y2;
    if (m1 != m2) return m1 < m2;
    return d1 < d2;
}

void check_date(int year, int month, int day) {
    if (month < 1 || month > 12 || day < 1 || day > 31) {
        throw std::invalid_argument("time: invalid calendar date");
    }
    // Reject e.g. 31 April by checking that the day count round-trips through the next month.
    const int ny = month == 12 ? year + 1 : year, nm = month == 12 ? 1 : month + 1;
    if (days_from_2000(year, month, day) >= days_from_2000(ny, nm, 1)) {
        throw std::invalid_argument("time: day beyond the end of the month");
    }
}

}  // namespace

long days_from_2000(int year, int month, int day) {
    // Days from civil (proleptic Gregorian), era-based: H. Hinnant, "chrono-Compatible Low-Level
    // Date Algorithms" (public domain). 10957 = days from 1970-01-01 to 2000-01-01.
    const long y = static_cast<long>(year) - (month <= 2 ? 1 : 0);
    const long era = (y >= 0 ? y : y - 399) / 400;
    const long yoe = y - era * 400;
    const long mp = (month + 9) % 12;
    const long doy = (153 * mp + 2) / 5 + day - 1;
    const long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468 - 10957;
}

int tai_minus_utc(int year, int month, int day, bool allow_extrapolation) {
    if (date_less(year, month, day, 1972, 1, 1)) {
        throw std::out_of_range("time: UTC before 1972 (no integer-second UTC)");
    }
    if (!allow_extrapolation && !date_less(year, month, day, kExpiryYear, kExpiryMonth, kExpiryDay)) {
        throw std::out_of_range("time: UTC beyond the leap-second table's expiry (2027-06-28)");
    }
    int value = kLeaps.front().value;
    for (const auto& l : kLeaps) {
        if (date_less(year, month, day, l.year, l.month, 1)) {
            break;
        }
        value = l.value;
    }
    return value;
}

double tt_from_utc(const UtcDate& u, bool allow_extrapolation) {
    check_date(u.year, u.month, u.day);
    if (u.hour < 0 || u.hour > 23 || u.minute < 0 || u.minute > 59 || !(u.second >= 0.0) || u.second >= 61.0) {
        throw std::invalid_argument("time: invalid time of day");
    }
    const double sod = u.hour * 3600.0 + u.minute * 60.0 + u.second;  // 86400.x inside a leap second
    const int dat = tai_minus_utc(u.year, u.month, u.day, allow_extrapolation);
    return static_cast<double>(days_from_2000(u.year, u.month, u.day)) * 86400.0 - 43200.0 + sod + dat + kTtMinusTai;
}

UtcDate utc_from_tt(double tt, bool allow_extrapolation) {
    // Guess the UTC day with the smallest TAI - UTC (10 s): the guess is then the right day or
    // the next one, never an earlier one, so it cannot fall before 1972 unless the instant
    // does. Step back a day if the time of day comes out negative.
    const double base = tt + 43200.0 - kTtMinusTai;  // seconds since 2000-01-01 00:00 TAI
    long day = static_cast<long>(std::floor((base - 10.0) / 86400.0));
    UtcDate out;
    for (int pass = 0; pass < 3; ++pass) {
        // civil from days (Hinnant), days counted from 2000-01-01
        const long z = day + 10957 + 719468;
        const long era = (z >= 0 ? z : z - 146096) / 146097;
        const long doe = z - era * 146097;
        const long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
        const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
        const long mp = (5 * doy + 2) / 153;
        const int d = static_cast<int>(doy - (153 * mp + 2) / 5 + 1);
        const int m = static_cast<int>(mp < 10 ? mp + 3 : mp - 9);
        const int y = static_cast<int>(yoe + era * 400 + (m <= 2 ? 1 : 0));
        const int dat = tai_minus_utc(y, m, d, allow_extrapolation);
        const double sod = base - dat - static_cast<double>(day) * 86400.0;
        // The day's length: 86401 s if TAI - UTC steps up at the next midnight.
        const int ny = m == 12 ? y + 1 : y;
        const int nm = m == 12 ? 1 : m + 1;
        const bool last = days_from_2000(ny, nm, 1) == day + 1;
        const int next_dat = last ? tai_minus_utc(ny, nm, 1, true) : dat;
        const double length = 86400.0 + (next_dat - dat);
        if (sod < 0.0) {
            --day;
            continue;
        }
        if (sod >= length) {
            ++day;
            continue;
        }
        out.year = y;
        out.month = m;
        out.day = d;
        if (sod >= 86400.0) {  // inside the leap second: 23:59:60.x
            out.hour = 23;
            out.minute = 59;
            out.second = 60.0 + (sod - 86400.0);
        } else {
            out.hour = static_cast<int>(sod / 3600.0);
            out.minute = static_cast<int>((sod - out.hour * 3600.0) / 60.0);
            out.second = sod - out.hour * 3600.0 - out.minute * 60.0;
        }
        return out;
    }
    throw std::runtime_error("time: utc_from_tt did not settle");
}

std::string format_utc(const UtcDate& u) {
    char buf[40];
    const double s = std::floor(u.second * 1000.0 + 0.5) / 1000.0;
    std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d:%02d:%06.3fZ", u.year, u.month, u.day, u.hour, u.minute, s);
    return buf;
}

double earth_rotation_angle(const UtcDate& u) {
    check_date(u.year, u.month, u.day);
    const double du = static_cast<double>(days_from_2000(u.year, u.month, u.day)) - 0.5 +
                      (u.hour * 3600.0 + u.minute * 60.0 + u.second) / 86400.0;
    // Split the fraction to keep precision: 1.00273781191135448 Du = Du + 0.00273781191135448 Du.
    double rev = std::fmod(0.7790572732640 + 0.00273781191135448 * du, 1.0) + std::fmod(du, 1.0);
    rev = std::fmod(rev, 1.0);
    if (rev < 0.0) {
        rev += 1.0;
    }
    return 2.0 * std::numbers::pi * rev;
}

}  // namespace vtvl::orbit::timescale
