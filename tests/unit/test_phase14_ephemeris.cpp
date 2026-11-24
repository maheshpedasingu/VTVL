// Phase 14: the JPL ephemeris and gravity level G3 (decisions F2, F3; GRAV-V2 against the
// ephemeris; vendored data in data/ephemeris with SHA-256 in SHA256SUMS, checked in Python).
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>

#include "orbit/ephemeris.hpp"
#include "orbit/freereturn.hpp"
#include "orbit/moon.hpp"
#include "orbit/propagator.hpp"
#include "orbit/time.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;
namespace fr = vtvl::orbit::freereturn;
namespace ts = vtvl::orbit::timescale;
const std::filesystem::path kData = std::filesystem::path(VTVL_SOURCE_DIR) / "data" / "ephemeris";
const std::string kMoonFile = (kData / "horizons_moon_geocentric_2026-11_2027-12_2h.txt").string();
const std::string kSunFile = (kData / "horizons_sun_geocentric_2026-11_2027-12_12h.txt").string();
constexpr double kDeg = std::numbers::pi / 180.0;

const Ephemeris& moon_eph() {
    static const Ephemeris e = Ephemeris::load(kMoonFile);
    return e;
}
const Ephemeris& sun_eph() {
    static const Ephemeris e = Ephemeris::load(kSunFile);
    return e;
}

double dist(const Vec3& a, const Vec3& b) { return vtvl::core::norm(a - b); }

template <class F>
bool throws(F&& f) {
    try {
        f();
    } catch (const std::exception&) {
        return true;
    }
    return false;
}

std::string read_all(const std::string& path) {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

std::string write_temp(const std::string& name, const std::string& text) {
    const auto p = std::filesystem::temp_directory_path() / name;
    std::ofstream(p) << text;
    return p.string();
}

}  // namespace

TEST(Phase14Ephemeris, VendoredTablesLoadWithTheExpectedHeaders) {
    const Ephemeris& m = moon_eph();
    const Ephemeris& s = sun_eph();
    EXPECT_TRUE(m.target() == "Moon (301)");
    EXPECT_TRUE(s.target() == "Sun (10)");
    EXPECT_TRUE(m.source() == "DE441" && s.source() == "DE441");
    EXPECT_NEAR(m.gm(), 4902.800066e9, 1.0);        // header: GM, km^3/s^2 = 4902.800066
    EXPECT_NEAR(s.gm(), 132712440041.93938e9, 1e6);  // header: GM, km^3/s^2 = 132712440041.93938
    EXPECT_TRUE(m.size() == 5113 && s.size() == 853);
    EXPECT_NEAR(m.step(), 7200.0, 0.0);
    EXPECT_NEAR(s.step(), 43200.0, 0.0);
    // 2026-11-01 00:00 TDB to 2028-01-01 00:00 TDB.
    EXPECT_NEAR(m.start(), static_cast<double>(ts::days_from_2000(2026, 11, 1)) * 86400.0 - 43200.0, 0.0);
    EXPECT_NEAR(m.end(), static_cast<double>(ts::days_from_2000(2028, 1, 1)) * 86400.0 - 43200.0, 0.0);
}

TEST(Phase14Ephemeris, AgreesWithSeparateHorizonsQueries) {
    // Two independent Horizons queries made on 2026-11-23/24 (see test_phase12c and the Phase 14
    // walkthrough): the Moon on 2026-11-23 00:00 TDB to full precision, and on 2026-11-01 02:00
    // TDB as reported to 0.1 m.
    const double t1 = (2461367.5 - 2451545.0) * 86400.0;
    EXPECT_LT(dist(moon_eph().position(t1),
                   1e3 * Vec3{2.880933528645971E+05, 1.937645770514130E+05, 1.174503644189951E+05}),
              1e-3);
    const double t2 = (2461345.5 + 2.0 / 24.0 - 2451545.0) * 86400.0;
    EXPECT_LT(dist(moon_eph().position(t2), 1e3 * Vec3{-175114.0664, 292736.2571, 143801.2077}), 1.0);
}

TEST(Phase14Ephemeris, HermiteInterpolationIsExactAtNodesAndAccurateBetween) {
    for (const Ephemeris* e : {&moon_eph(), &sun_eph()}) {
        // At the tabulated epochs: the table itself.
        for (std::size_t i : {std::size_t{0}, std::size_t{17}, e->size() - 1}) {
            EXPECT_LT(dist(e->state(e->time_of(i)).r, e->record(i).r), 1e-6);
            EXPECT_LT(dist(e->state(e->time_of(i)).v, e->record(i).v), 1e-9);
        }
        // Leave every other record out and predict it: the error at twice the step is 16 times
        // the error at the step (fourth order), measured 3.9 m (Moon, 4 h) and 91 m (Sun, 24 h).
        std::vector<double> t;
        std::vector<State> s;
        for (std::size_t i = 0; i < e->size(); i += 2) {
            t.push_back(e->time_of(i));
            s.push_back(e->record(i));
        }
        const Ephemeris half = Ephemeris::from_records(t, s, "", 0.0);
        double worst = 0.0;
        for (std::size_t i = 1; i + 1 < e->size(); i += 2) {
            worst = std::max(worst, dist(half.position(e->time_of(i)), e->record(i).r));
        }
        EXPECT_LT(worst, e == &moon_eph() ? 6.0 : 150.0);  // so at the table step: < 0.4 m, < 10 m
    }
    // Velocity is the derivative of the interpolated position, continuous across a node.
    const Ephemeris& m = moon_eph();
    const double tn = m.time_of(100);
    const Vec3 fd = (m.position(tn + 1.0) - m.position(tn - 1.0)) / 2.0;
    EXPECT_LT(dist(fd, m.state(tn).v), 1e-6);
    EXPECT_LT(dist(m.state(tn - 1e-6).v, m.state(tn + 1e-6).v), 1e-6);
}

TEST(Phase14Ephemeris, RefusesTimesOutsideTheTableAndBadFiles) {
    EXPECT_TRUE(throws([] { (void)moon_eph().state(moon_eph().start() - 1.0); }));
    EXPECT_TRUE(throws([] { (void)moon_eph().state(moon_eph().end() + 1.0); }));
    EXPECT_FALSE(throws([] { (void)moon_eph().state(moon_eph().end()); }));
    EXPECT_TRUE(throws([] { (void)Ephemeris::load("no_such_file.txt"); }));
    const std::string good = read_all(kSunFile);
    const auto edited = [&](const std::string& from, const std::string& to) {
        std::string s = good;
        const auto k = s.find(from);
        if (k == std::string::npos) throw std::logic_error("test text not found: " + from);
        s.replace(k, from.size(), to);
        return s;
    };
    const std::string frame = write_temp("vtvl_eph_frame.txt", edited("Reference frame : ICRF", "Reference frame : FK4"));
    EXPECT_TRUE(throws([&] { (void)Ephemeris::load(frame); }));
    const std::string centre = write_temp("vtvl_eph_centre.txt", edited("Center body name: Earth (399)", "Center body name: Sun (10)"));
    EXPECT_TRUE(throws([&] { (void)Ephemeris::load(centre); }));
    const std::string date = write_temp("vtvl_eph_date.txt", edited("A.D. 2026-Nov-01 12:00:00.0000", "A.D. 2026-Nov-01 12:00:01.0000"));
    EXPECT_TRUE(throws([&] { (void)Ephemeris::load(date); }));  // disagrees with its Julian date
    const std::string cut = write_temp("vtvl_eph_cut.txt", good.substr(0, good.find("$$EOE")));
    EXPECT_TRUE(throws([&] { (void)Ephemeris::load(cut); }));
}

TEST(Phase14Ephemeris, GravV2_AnalyticMoonAgainstDe441OverTheWholeTable) {
    // The ANALYTIC Moon (G2) against the JPL table, hourly over 14 months. Measured: up to
    // 24 809 km in position, 3.90 deg in direction, 7310 km in distance.
    const Ephemeris& m = moon_eph();
    double pos = 0.0, dir = 0.0, range = 0.0;
    for (double t = m.start(); t <= m.end(); t += 3600.0) {
        const Vec3 a = moon::position(t), b = m.position(t);
        pos = std::max(pos, dist(a, b));
        dir = std::max(dir, std::acos(vtvl::core::dot(a, b) / (vtvl::core::norm(a) * vtvl::core::norm(b))));
        range = std::max(range, std::abs(vtvl::core::norm(a) - vtvl::core::norm(b)));
    }
    EXPECT_LT(pos, 30'000e3);
    EXPECT_LT(dir, 4.5 * kDeg);
    EXPECT_LT(range, 9'000e3);
    EXPECT_GT(pos, 5'000e3);  // and it is not secretly the same model
}

TEST(Phase14Gravity, G3AddsTheSunsTideAndUsesTheEphemerisMoon) {
    GravityModel g3;
    g3.kind = Gravity::EarthMoonSun;
    g3.moon_ephemeris = &moon_eph();
    g3.sun_ephemeris = &sun_eph();
    g3.epoch_tdb_s = ts::tt_from_utc({2027, 3, 1, 0, 0, 0.0});
    GravityModel g1;
    const Vec3 r{42'164e3, 0, 0};
    // Sun's term: tidal acceleration mu_S/d^3 (3 (r.d)d - r) to O(r/d) ~ 3e-4.
    const Vec3 rs = sun_eph().position(g3.epoch_tdb_s);
    const Vec3 rm = moon_eph().position(g3.epoch_tdb_s);
    const double d = vtvl::core::norm(rs);
    const Vec3 dh = rs / d;
    const Vec3 sun_tide = sun_eph().gm() / (d * d * d) * (3 * vtvl::core::dot(r, dh) * dh - r);
    const Vec3 dm = r - rm;
    const Vec3 moon_term = -moon_eph().gm() * (dm / std::pow(vtvl::core::norm(dm), 3) + rm / std::pow(vtvl::core::norm(rm), 3));
    const Vec3 sun_term = gravity_acceleration(g3, r, 0.0) - gravity_acceleration(g1, r, 0.0) - moon_term;
    EXPECT_LT(dist(sun_term, sun_tide), 1e-3 * vtvl::core::norm(sun_tide));
    EXPECT_GT(vtvl::core::norm(sun_tide), 1e-6);  // about 3.5e-6 m/s^2 at GEO, half the Moon's
    // Moon state for G3 is the ephemeris; G3 without tables is refused.
    EXPECT_LT(dist(moon_state(g3, 100.0).r, moon_eph().position(g3.epoch_tdb_s + 100.0)), 1e-9);
    EXPECT_NEAR(moon_gm(g3), moon_eph().gm(), 0.0);
    GravityModel bad;
    bad.kind = Gravity::EarthMoonSun;
    EXPECT_TRUE(throws([&] { (void)gravity_acceleration(bad, r, 0.0); }));
}

TEST(Phase14FreeReturn, G3DesignClosesAndTheG2DesignWouldHitTheMoon) {
    fr::Spec g2;
    g2.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc({2027, 1, 10, 0, 0, 0.0}));
    fr::Spec g3 = g2;
    g3.moon_ephemeris = &moon_eph();
    g3.sun_ephemeris = &sun_eph();
    const fr::Design d3 = fr::design(g3);
    ASSERT_TRUE(d3.converged);
    EXPECT_NEAR(d3.analysis.perilune.altitude, 250e3, 1.0);
    EXPECT_NEAR(d3.analysis.perilune.out_of_plane, 0.0, 1.0);
    EXPECT_NEAR(d3.analysis.entry.fpa_deg, -6.5, 1e-6);
    EXPECT_GT(d3.analysis.perilune.energy, 0.0);
    // The same targets in G2 need a burn within a few m/s of the G3 one ...
    const fr::Design d2 = fr::design(g2);
    ASSERT_TRUE(d2.converged);
    EXPECT_LT(std::abs(vtvl::core::norm(d3.dv) - vtvl::core::norm(d2.dv)), 5.0);  // measured 0.95 m/s
    // ... but the G2 design flown in G3 misses by hundreds of km at the Moon: measured -946 km,
    // through the Moon. The analytic Moon is good enough to find a design, not to fly one.
    const auto a = fr::analyse({d2.park.r, d2.park.v + d2.dv}, g3);
    ASSERT_TRUE(a.perilune.found);
    EXPECT_LT(a.perilune.altitude, 0.0);
}
