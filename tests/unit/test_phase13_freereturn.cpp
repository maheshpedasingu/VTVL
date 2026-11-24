// Phase 13: P3 free-return design (decisions E2, F5; ORB-03; TRF-V1 "free return closes on
// target"). Gravity G2 with the ANALYTIC Moon. Python cross-check: python/tests/test_orbit.py.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "orbit/frames.hpp"
#include "orbit/freereturn.hpp"
#include "orbit/time.hpp"

namespace {

using namespace vtvl::orbit;
using vtvl::core::Vec3;
namespace fr = vtvl::orbit::freereturn;
namespace ts = vtvl::orbit::timescale;
constexpr double kDeg = std::numbers::pi / 180.0;

fr::Spec spec_at(int y, int m, int d) {
    fr::Spec s;
    s.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc({y, m, d, 0, 0, 0.0}));
    return s;
}

GravityModel g2(const fr::Spec& s) {
    GravityModel g;
    g.kind = Gravity::EarthMoon;
    g.epoch_tdb_s = s.tli_tdb_s;
    return g;
}

}  // namespace

TEST(Phase13FreeReturn, TrfV1_DesignClosesOnItsTargets) {
    const fr::Spec spec = spec_at(2027, 1, 10);
    const fr::Design d = fr::design(spec);
    ASSERT_TRUE(d.converged);
    const auto& a = d.analysis;
    // Targets met.
    EXPECT_NEAR(a.perilune.altitude, spec.perilune_altitude, 1.0);
    EXPECT_NEAR(a.perilune.out_of_plane, 0.0, 1.0);
    ASSERT_TRUE(a.entry.reached);
    EXPECT_NEAR(a.entry.fpa_deg, spec.entry_fpa_deg, 1e-6);
    // Physics of a lunar free return: an unbound flyby (positive energy relative to the Moon,
    // E2/Part 2: logged as a flyby, never as an orbit), TLI of about 3.1 km/s from 200 km,
    // return at about 11 km/s, perilune after about 3 days and entry after about 5 to 7.
    EXPECT_GT(a.perilune.energy, 0.0);
    const double r_p = fr::kMoonRadius + a.perilune.altitude;
    EXPECT_NEAR(a.perilune.energy, 0.5 * a.perilune.speed * a.perilune.speed - moon::kGm / r_p, 1e-6);
    EXPECT_GT(a.perilune.speed, std::sqrt(2.0 * moon::kGm / r_p));  // above lunar escape speed
    EXPECT_GT(vtvl::core::norm(d.dv), 3'050.0);
    EXPECT_LT(vtvl::core::norm(d.dv), 3'250.0);
    EXPECT_GT(a.entry.speed, 10'800.0);
    EXPECT_LT(a.entry.speed, 11'200.0);
    EXPECT_GT(a.perilune.t, 2.5 * 86400);
    EXPECT_LT(a.perilune.t, 3.5 * 86400);
    EXPECT_GT(a.entry.t, 5.0 * 86400);
    EXPECT_LT(a.entry.t, 7.0 * 86400);
    // The parking orbit is circular at 200 km and the TLI is the only manoeuvre.
    EXPECT_NEAR(vtvl::core::norm(d.park.r), earth::kRadius + spec.park_altitude, 1e-6);
    EXPECT_NEAR(vtvl::core::dot(d.park.r, d.park.v), 0.0, 1e-3);
}

TEST(Phase13FreeReturn, TrfV1_OneUninterruptedFlightReproducesTheAnalysis) {
    // The analysis flies in 30-minute pieces and finds events by root finding. One propagation
    // from TLI straight to each event time must land on the same states.
    const fr::Spec spec = spec_at(2027, 1, 10);
    const fr::Design d = fr::design(spec);
    ASSERT_TRUE(d.converged);
    const GravityModel g = g2(spec);
    const State s0{d.park.r, d.park.v + d.dv};
    const auto p = propagate(s0, 0.0, d.analysis.perilune.t, g);
    ASSERT_TRUE(p.ok);
    const Vec3 rm = moon::position(spec.tli_tdb_s + d.analysis.perilune.t);
    EXPECT_NEAR(vtvl::core::norm(p.state.r - rm) - fr::kMoonRadius, d.analysis.perilune.altitude, 1.0);
    const auto e = propagate(s0, 0.0, d.analysis.entry.t, g);
    ASSERT_TRUE(e.ok);
    EXPECT_NEAR(ecef_to_geodetic(e.state.r).h, spec.entry_altitude, 50.0);
    const double fpa = std::asin(vtvl::core::dot(e.state.r, e.state.v) /
                                 (vtvl::core::norm(e.state.r) * vtvl::core::norm(e.state.v))) / kDeg;
    EXPECT_NEAR(fpa, spec.entry_fpa_deg, 1e-3);
    // Perilune is the closest approach: a 60-second brute-force scan around it finds nothing closer.
    double closest = 1e30;
    for (double t = d.analysis.perilune.t - 3600.0; t <= d.analysis.perilune.t + 3600.0; t += 60.0) {
        const auto s = propagate(s0, 0.0, t, g);
        closest = std::min(closest, vtvl::core::norm(s.state.r - moon::position(spec.tli_tdb_s + t)));
    }
    EXPECT_GE(closest - fr::kMoonRadius, d.analysis.perilune.altitude - 1.0);
    EXPECT_LT(closest - fr::kMoonRadius, d.analysis.perilune.altitude + 1'000.0);
}

// Full validation (T-01): a campaign or sweep; runs with ctest -L full (CI runs it).
TEST(Phase13FreeReturn, Full_TrfV1_DifferentTargetsAndDatesAreComputedNotStored) {
    // ORB-03: nothing hand-entered. Other targets and another date give other converged designs.
    fr::Spec spec = spec_at(2027, 1, 18);
    spec.perilune_altitude = 3'000e3;
    spec.entry_fpa_deg = -7.5;
    const fr::Design d = fr::design(spec);
    ASSERT_TRUE(d.converged);
    EXPECT_NEAR(d.analysis.perilune.altitude, 3'000e3, 1.0);
    EXPECT_NEAR(d.analysis.entry.fpa_deg, -7.5, 1e-6);
    EXPECT_GT(d.analysis.perilune.energy, 0.0);
    const fr::Design d0 = fr::design(spec_at(2027, 1, 10));
    ASSERT_TRUE(d0.converged);
    EXPECT_GT(vtvl::core::norm(d.park.r - d0.park.r), 1'000e3);  // geometry follows the Moon
}

TEST(Phase13FreeReturn, AnalysisFindsAnEntryInsideOneSampleInterval) {
    // Regression for a bug found during the work: a steep return can dip below the entry
    // interface and climb back out within one 30-minute interval (both ends above 120 km).
    // On the 2027-01-14 design the samples either side of perigee are at 3096 and 2764 km, and
    // the perigee is at 37 km: an interface at 1000 km is crossed down and up again inside that
    // one interval. It must still be found, before the perigee.
    fr::Spec spec = spec_at(2027, 1, 14);
    const fr::Design d = fr::design(spec);
    ASSERT_TRUE(d.converged);
    fr::Spec high = spec;
    high.entry_altitude = 1'000e3;
    const auto a = fr::analyse({d.park.r, d.park.v + d.dv}, high);
    ASSERT_TRUE(a.entry.reached);
    EXPECT_LT(a.entry.t, d.analysis.entry.t);
    EXPECT_LT(a.entry.fpa_deg, 0.0);
    EXPECT_NEAR(a.return_perigee_radius, d.analysis.return_perigee_radius, 1.0);
}

TEST(Phase13FreeReturn, NoEntryWhenTheReturnMissesTheAtmosphere) {
    // A plain highly elliptical orbit with perigee at 500 km never reaches 120 km, and it has no
    // lunar flyby: the analysis says so instead of inventing events.
    fr::Spec spec = spec_at(2027, 1, 10);
    spec.max_days = 3.0;
    const State s0 = elements_to_state({20'000e3, 0.65, 10 * kDeg, 0.0, 0.0, 0.0}, earth::kMu);
    const auto a = fr::analyse(s0, spec);
    EXPECT_FALSE(a.entry.reached);
}
