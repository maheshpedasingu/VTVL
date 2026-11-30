// DC-6a (docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-03, DC6-08): the site-targeted return. Python checks:
// python/tests/test_dc6a.py.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <numbers>

#include "orbit/entry_guidance.hpp"
#include "orbit/frames.hpp"
#include "orbit/freereturn.hpp"
#include "orbit/mcc.hpp"
#include "orbit/propagator.hpp"
#include "orbit/time.hpp"

namespace {

using vtvl::core::Vec3;
namespace fr = vtvl::orbit::freereturn;
namespace mc = vtvl::orbit::mcc;
namespace ts = vtvl::orbit::timescale;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kR = vtvl::orbit::earth::kRadius;

// An entry state at the equator, longitude 0, moving east (ground-relative), at a given TT.
vtvl::orbit::State equator_east(double tt) {
    const double th = ts::earth_rotation_angle(ts::utc_from_tt(tt));
    const vtvl::orbit::State ecef{{kR + 120e3, 0.0, 0.0}, {-800.0, 11000.0, 0.0}};   // descending, heading east
    return vtvl::orbit::ecef_to_eci(ecef, th);
}

}  // namespace

TEST(DC6Site, GeometryAlongAndAcrossTheTrack) {
    const double tt = ts::tt_from_utc({2027, 1, 29, 12, 0, 0.0});
    const auto e = equator_east(tt);
    // A site 10 deg east on the equator: 10 deg along the track, on it.
    auto g = fr::site_geometry(e, tt, 0.0, 10.0 * kDeg);
    EXPECT_NEAR(g.along, kR * 10.0 * kDeg, 1.0);
    EXPECT_NEAR(g.cross, 0.0, 1e-6);
    EXPECT_NEAR(g.heading_rad, 90.0 * kDeg, 1e-9);
    EXPECT_NEAR(g.entry_lat_rad, 0.0, 1e-12);
    EXPECT_NEAR(g.entry_lon_rad, 0.0, 1e-12);
    // A site north of the entry point: left of the eastward track, not along it. On the equator the geodetic and
    // geocentric latitudes agree, so use a small latitude where they differ by little.
    g = fr::site_geometry(e, tt, 1.0 * kDeg, 0.0);
    EXPECT_NEAR(g.along, 0.0, 1.0);
    EXPECT_TRUE(g.cross > 0.0);
    EXPECT_NEAR(g.cross, kR * std::atan(std::tan(1.0 * kDeg) * (1.0 - 1.0 / 298.257223563) * (1.0 - 1.0 / 298.257223563)),
                10.0);
}

struct P13 {
    fr::Spec spec;
    fr::Design d;
    double theta_entry{0};
    vtvl::orbit::entry::GroundTarget site{};
};

const P13& p13() {   // the Phase 13 design (G2) and the point 3,000 km along its entry track
    static const P13 c = [] {
        P13 x;
        x.spec.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc({2027, 1, 10, 0, 0, 0.0}));
        x.d = fr::design(x.spec);
        const double te = x.spec.tli_tdb_s + x.d.analysis.entry.t;
        x.theta_entry = ts::earth_rotation_angle(ts::utc_from_tt(te));
        x.site = vtvl::orbit::entry::target_downrange(x.d.analysis.entry.state, x.theta_entry, 3'000e3);
        return x;
    }();
    return c;
}

// DC6-08: given a site where the design already puts it, the site stage leaves the design unchanged (measured:
// |ddv| below 1e-6 m/s; the test allows 0.1 m/s).
TEST(DC6Site, SiteWhereTheDesignPutsItChangesLittle) {
    const P13& c = p13();
    ASSERT_TRUE(c.d.analysis.entry.reached);
    fr::Spec s = c.spec;
    s.site_given = true;
    s.site_lat_rad = c.site.lat;
    s.site_lon_rad = c.site.lon;
    s.site_downrange_m = 3'000e3;
    const fr::Design d = fr::design(s);
    std::printf("DC6Site: %s, |ddv| %.6f m/s, along %.3f m, cross %.3f m\n", d.message.c_str(),
                vtvl::core::norm(d.dv - c.d.dv), d.site.along, d.site.cross);
    EXPECT_TRUE(d.converged);
    EXPECT_NEAR(d.site.along, 3'000e3, 1.0);
    EXPECT_NEAR(d.site.cross, 0.0, 1.0);
    EXPECT_NEAR(d.analysis.entry.fpa_deg, -6.5, 1e-5);
    EXPECT_TRUE(vtvl::core::norm(d.dv - c.d.dv) < 0.1);
}

// The site-aimed correction from a slightly wrong state meets the three site conditions.
TEST(DC6Site, SiteCorrectionMeetsTheSiteConditions) {
    const P13& c = p13();
    fr::Spec s = c.spec;
    s.site_given = true;
    s.site_lat_rad = c.site.lat;
    s.site_lon_rad = c.site.lon;
    s.site_downrange_m = 3'000e3;
    vtvl::orbit::GravityModel g;
    g.kind = vtvl::orbit::Gravity::EarthMoon;
    g.epoch_tdb_s = c.spec.tli_tdb_s;
    vtvl::orbit::IntegrationOptions opt;
    const double t1 = 6 * 3600.0;
    const auto s1 = vtvl::orbit::propagate({c.d.park.r, c.d.park.v + c.d.dv}, 0.0, t1, g, opt).state;
    const mc::Correction k = mc::solve({s1.r, s1.v + Vec3{0.02, -0.03, 0.01}}, c.spec.tli_tdb_s + t1, s, true);
    std::printf("DC6Site mcc: %s, |dv| %.4f m/s\n", k.message.c_str(), vtvl::core::norm(k.dv));
    ASSERT_TRUE(k.predicted.entry_reached);
    const auto sg = fr::site_geometry(k.predicted.entry_state, k.predicted.entry_tdb_s, s.site_lat_rad, s.site_lon_rad);
    EXPECT_NEAR(sg.along, 3'000e3, 10.0);
    EXPECT_NEAR(sg.cross, 0.0, 10.0);
    EXPECT_NEAR(k.predicted.entry_fpa_deg, -6.5, 1e-5);
    EXPECT_TRUE(k.converged);
}
