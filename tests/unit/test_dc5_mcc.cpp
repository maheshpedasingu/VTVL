// DC-5c (docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-04): mid-course corrections. Python campaign and checks:
// python/tests/test_dc5c_campaign.py.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

#include "orbit/freereturn.hpp"
#include "orbit/mcc.hpp"
#include "orbit/propagator.hpp"
#include "orbit/time.hpp"

namespace {

using vtvl::core::Vec3;
namespace fr = vtvl::orbit::freereturn;
namespace mc = vtvl::orbit::mcc;
namespace ts = vtvl::orbit::timescale;

struct Case {
    fr::Spec spec;
    fr::Design d;
};

const Case& p13() {   // the Phase 13 design (G2), computed once
    static const Case c = [] {
        Case x;
        x.spec.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc({2027, 1, 10, 0, 0, 0.0}));
        x.d = fr::design(x.spec);
        return x;
    }();
    return c;
}

vtvl::orbit::State coast(const vtvl::orbit::State& s, double t) {   // G2 from the TLI epoch
    vtvl::orbit::GravityModel g;
    g.kind = vtvl::orbit::Gravity::EarthMoon;
    g.epoch_tdb_s = p13().spec.tli_tdb_s;
    vtvl::orbit::IntegrationOptions opt;
    return vtvl::orbit::propagate(s, 0.0, t, g, opt).state;
}

}  // namespace

TEST(DC5Mcc, BeforeThePeriluneTheOutcomeIsTheFreeReturnAnalysis) {
    const Case& c = p13();
    const vtvl::orbit::State s0{c.d.park.r, c.d.park.v + c.d.dv};
    const mc::Outcome o = mc::evaluate(s0, c.spec.tli_tdb_s, c.spec, true);
    ASSERT_TRUE(o.ok && o.perilune_found && o.entry_reached);
    EXPECT_TRUE(o.perilune_altitude == c.d.analysis.perilune.altitude);
    EXPECT_TRUE(o.entry_fpa_deg == c.d.analysis.entry.fpa_deg);
    EXPECT_TRUE(o.entry_t == c.d.analysis.entry.t);
}

TEST(DC5Mcc, AfterThePeriluneTheEntryAgreesWithTheWholeFlight) {
    const Case& c = p13();
    const double t2 = c.d.analysis.perilune.t + 12 * 3600.0;
    const vtvl::orbit::State s2 = coast({c.d.park.r, c.d.park.v + c.d.dv}, t2);
    const mc::Outcome o = mc::evaluate(s2, c.spec.tli_tdb_s + t2, c.spec, false);
    ASSERT_TRUE(o.ok && o.entry_reached);
    EXPECT_FALSE(o.perilune_found);
    // The same trajectory integrated from another start: measured 1.3e-5 deg and 1 ms in G3 (DC-5c report).
    EXPECT_NEAR(o.entry_fpa_deg, c.d.analysis.entry.fpa_deg, 1e-4);
    EXPECT_NEAR(o.entry_t + t2, c.d.analysis.entry.t, 0.01);
}

// A small velocity error d at MCC-1: -d would undo it, so the minimum-norm correction is no larger than |d|.
TEST(DC5Mcc, BeforeThePeriluneTheCorrectionMeetsTheRequirementsWithAtMostTheError) {
    const Case& c = p13();
    const double t1 = 86400.0;
    const vtvl::orbit::State s1 = coast({c.d.park.r, c.d.park.v + c.d.dv}, t1);
    const Vec3 d{0.03, -0.02, 0.04};
    const mc::Correction k = mc::solve({s1.r, s1.v + d}, c.spec.tli_tdb_s + t1, c.spec, true);
    std::printf("DC5Mcc before: %s, |dv| %.6f against |d| %.6f\n", k.message.c_str(), vtvl::core::norm(k.dv), vtvl::core::norm(d));
    ASSERT_TRUE(k.predicted.ok && k.predicted.entry_reached);
    EXPECT_NEAR(k.predicted.perilune_altitude, c.spec.perilune_altitude, 1.0);
    EXPECT_NEAR(k.predicted.entry_fpa_deg, c.spec.entry_fpa_deg, 1e-5);
    EXPECT_TRUE(vtvl::core::norm(k.dv) <= vtvl::core::norm(d) * 1.001);
}

TEST(DC5Mcc, AfterThePeriluneOnlyTheEntryAngleIsCorrected) {
    const Case& c = p13();
    const double t3 = c.d.analysis.entry.t - 12 * 3600.0;
    const vtvl::orbit::State s3 = coast({c.d.park.r, c.d.park.v + c.d.dv}, t3);
    const Vec3 d{0.02, 0.01, -0.02};
    const mc::Correction k = mc::solve({s3.r, s3.v + d}, c.spec.tli_tdb_s + t3, c.spec, false);
    std::printf("DC5Mcc after: %s, |dv| %.6f against |d| %.6f\n", k.message.c_str(), vtvl::core::norm(k.dv), vtvl::core::norm(d));
    ASSERT_TRUE(k.predicted.entry_reached);
    EXPECT_NEAR(k.predicted.entry_fpa_deg, c.spec.entry_fpa_deg, 1e-5);
    // One condition: much less than undoing the whole error.
    EXPECT_TRUE(vtvl::core::norm(k.dv) < vtvl::core::norm(d));
}

TEST(DC5Mcc, NoErrorNoCorrection) {
    const Case& c = p13();
    const double t1 = 86400.0;
    const vtvl::orbit::State s1 = coast({c.d.park.r, c.d.park.v + c.d.dv}, t1);
    const mc::Correction k = mc::solve(s1, c.spec.tli_tdb_s + t1, c.spec, true);
    EXPECT_TRUE(vtvl::core::norm(k.dv) < 0.1);   // below the DC5-04 skip threshold
}
