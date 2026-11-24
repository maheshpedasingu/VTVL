// ephemeris.cpp - see ephemeris.hpp.
#include "orbit/ephemeris.hpp"

#include "orbit/time.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace vtvl::orbit {

namespace {

std::string trim(const std::string& s) {
    const auto a = s.find_first_not_of(" \t\r");
    const auto b = s.find_last_not_of(" \t\r");
    return a == std::string::npos ? std::string{} : s.substr(a, b - a + 1);
}

double parse_number(const std::string& field, const std::string& what, std::size_t line) {
    const std::string f = trim(field);
    char* end = nullptr;
    const double v = std::strtod(f.c_str(), &end);
    if (f.empty() || end != f.c_str() + f.size() || !std::isfinite(v)) {
        throw std::runtime_error("ephemeris: line " + std::to_string(line) + ": bad " + what + " '" + f + "'");
    }
    return v;
}

// JD (TDB) to seconds since J2000 without losing precision in the large integer part.
double jd_to_seconds(const std::string& field, std::size_t line) {
    const std::string f = trim(field);
    const auto dot = f.find('.');
    const std::string ip = f.substr(0, dot);
    const std::string fp = dot == std::string::npos ? std::string{"0"} : "0" + f.substr(dot);
    const double whole = parse_number(ip, "Julian date", line);
    const double frac = parse_number(fp, "Julian date", line);
    return ((whole - 2451545.0) + frac) * 86400.0;
}

// "A.D. 2026-Nov-01 02:00:00.0000" (TDB) to seconds since J2000: exact, unlike the Julian date
// column, which Horizons prints to 9 decimals (about 0.1 ms).
double calendar_to_seconds(const std::string& field, std::size_t line) {
    static const std::regex re(R"(A\.D\.\s+(\d{4})-([A-Za-z]{3})-(\d{2})\s+(\d{2}):(\d{2}):(\d{2}(?:\.\d+)?))");
    std::smatch m;
    const std::string f = trim(field);
    if (!std::regex_match(f, m, re)) {
        throw std::runtime_error("ephemeris: line " + std::to_string(line) + ": bad calendar date '" + f + "'");
    }
    static const char* months[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    int month = 0;
    for (int k = 0; k < 12; ++k) {
        if (m[2].str() == months[k]) month = k + 1;
    }
    if (month == 0) {
        throw std::runtime_error("ephemeris: line " + std::to_string(line) + ": bad month '" + m[2].str() + "'");
    }
    const long days = timescale::days_from_2000(std::stoi(m[1].str()), month, std::stoi(m[3].str()));
    return static_cast<double>(days) * 86400.0 - 43200.0 + std::stoi(m[4].str()) * 3600.0 + std::stoi(m[5].str()) * 60.0 +
           std::stod(m[6].str());
}

}  // namespace

Ephemeris Ephemeris::from_records(std::vector<double> t, std::vector<State> s, std::string target, double gm) {
    if (t.size() < 4 || t.size() != s.size()) {
        throw std::runtime_error("ephemeris: need at least 4 records");
    }
    Ephemeris e;
    e.step_ = t[1] - t[0];
    for (std::size_t i = 1; i < t.size(); ++i) {
        if (!(std::abs((t[i] - t[i - 1]) - e.step_) <= 1e-6 * e.step_) || !(e.step_ > 0.0)) {
            throw std::runtime_error("ephemeris: records are not at a uniform increasing step (record " +
                                     std::to_string(i) + ")");
        }
    }
    e.t_ = std::move(t);
    e.s_ = std::move(s);
    e.target_ = std::move(target);
    e.gm_ = gm;
    e.source_ = "records";
    return e;
}

Ephemeris Ephemeris::load(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("ephemeris: cannot open " + path);
    }
    std::vector<std::string> header;
    std::string line;
    std::size_t n = 0;
    bool in_data = false, ended = false;
    std::vector<double> t;
    std::vector<State> s;
    while (std::getline(in, line)) {
        ++n;
        const std::string l = trim(line);
        if (!in_data) {
            if (l == "$$SOE") {
                in_data = true;
                continue;
            }
            header.push_back(line);
            continue;
        }
        if (l == "$$EOE") {
            ended = true;
            break;
        }
        if (l.empty()) {
            continue;
        }
        // JDTDB, Calendar Date (TDB), X, Y, Z, VX, VY, VZ,
        std::vector<std::string> f;
        std::stringstream ss(l);
        std::string item;
        while (std::getline(ss, item, ',')) f.push_back(item);
        if (f.size() < 8) {
            throw std::runtime_error("ephemeris: line " + std::to_string(n) + ": expected 8 CSV fields");
        }
        const double tc = calendar_to_seconds(f[1], n);
        if (std::abs(tc - jd_to_seconds(f[0], n)) > 1e-3) {
            throw std::runtime_error("ephemeris: line " + std::to_string(n) + ": Julian date and calendar date disagree");
        }
        t.push_back(tc);
        State st;
        st.r = 1e3 * core::Vec3{parse_number(f[2], "X", n), parse_number(f[3], "Y", n), parse_number(f[4], "Z", n)};
        st.v = 1e3 * core::Vec3{parse_number(f[5], "VX", n), parse_number(f[6], "VY", n), parse_number(f[7], "VZ", n)};
        s.push_back(st);
    }
    if (!in_data || !ended) {
        throw std::runtime_error("ephemeris: " + path + ": no $$SOE ... $$EOE data block");
    }
    std::string all;
    for (const auto& h : header) all += h + "\n";
    const auto require = [&](const std::regex& re, const std::string& what) {
        if (!std::regex_search(all, re)) {
            throw std::runtime_error("ephemeris: " + path + ": header does not show " + what);
        }
    };
    require(std::regex("Horizons", std::regex::icase), "JPL Horizons as the source");
    require(std::regex(R"(Center body name:\s*Earth \(399\))"), "the Earth (399) as centre");
    require(std::regex(R"(Reference frame\s*:\s*ICRF)"), "the ICRF frame");
    require(std::regex(R"(TDB)"), "TDB time");
    require(std::regex(R"(Output units\s*:\s*KM-S)"), "km and km/s units");
    require(std::regex(R"(Output type\s*:\s*GEOMETRIC)", std::regex::icase), "geometric states (no light time)");
    Ephemeris e = from_records(std::move(t), std::move(s), "", 0.0);
    std::smatch m;
    if (std::regex_search(all, m, std::regex(R"(Target body name:\s*([^{\n]*?)\s*(\{|\n))"))) {
        e.target_ = trim(m[1].str());
    }
    if (std::regex_search(all, m, std::regex(R"((DE-?\d{3,4}))"))) {
        e.source_ = m[1].str();
    } else {
        throw std::runtime_error("ephemeris: " + path + ": header names no DE ephemeris");
    }
    // Body data: "GM, km^3/s^2 = 4902.800066" (Moon) or "GM, km^3/s^2 = 132712440041.279419" (Sun),
    // with spacing that varies between bodies.
    if (std::regex_search(all, m, std::regex(R"(GM,?\s*\(?km\^3/s\^2\)?\s*=\s*([0-9]+\.?[0-9]*(?:[eE][+-]?[0-9]+)?))"))) {
        e.gm_ = std::strtod(m[1].str().c_str(), nullptr) * 1e9;
    }
    return e;
}

State Ephemeris::state(double tdb_s) const {
    if (!(tdb_s >= t_.front() && tdb_s <= t_.back())) {
        throw std::out_of_range("ephemeris: time outside the tabulated span of " + target_);
    }
    std::size_t i = static_cast<std::size_t>((tdb_s - t_.front()) / step_);
    if (i >= t_.size() - 1) {
        i = t_.size() - 2;
    }
    const double h = t_[i + 1] - t_[i];
    const double x = (tdb_s - t_[i]) / h;
    const State& a = s_[i];
    const State& b = s_[i + 1];
    // Cubic Hermite: p(x) = h00 pa + h10 h va + h01 pb + h11 h vb, and p'(x)/h for the velocity.
    const double x2 = x * x, x3 = x2 * x;
    const double h00 = 2 * x3 - 3 * x2 + 1, h10 = x3 - 2 * x2 + x, h01 = -2 * x3 + 3 * x2, h11 = x3 - x2;
    const double d00 = 6 * x2 - 6 * x, d10 = 3 * x2 - 4 * x + 1, d01 = -6 * x2 + 6 * x, d11 = 3 * x2 - 2 * x;
    State out;
    out.r = h00 * a.r + (h10 * h) * a.v + h01 * b.r + (h11 * h) * b.v;
    out.v = (d00 / h) * a.r + d10 * a.v + (d01 / h) * b.r + d11 * b.v;
    return out;
}

}  // namespace vtvl::orbit
