// Phase 20: downrange booster recovery, 3-DoF (decisions P20-01 to P20-05).
//   - the atmosphere as flown (P20-04): wind drifts a fall, the ceiling switches it off, the density
//     scale slows it;
//   - the downrange site (P20-01/P20-03): the natural impact of the given state, the abort zone 5 km
//     uprange of it, computed from the NOMINAL atmosphere only; inconsistent geometry refused;
//   - the steered entry burn (P20-02): the commanded tilt never exceeds its limit, an infeasible
//     entry is reported as such (FULL: about 10 s).
// The mission-scale downrange flight and the dispersion study are tested from Python
// (python/tests/test_downrange.py). All geometry and values are HYPOTHETICAL, UNRESOLVED.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <string>

#include "orbit/constants.hpp"
#include "orbit/frames.hpp"
#include "orbit/recovery.hpp"

namespace {

using namespace vtvl::orbit;
namespace rc = vtvl::orbit::recovery;
using vtvl::core::Vec3;

const Vec3 kOmega{0.0, 0.0, earth::kRotationRate};

rc::Booster booster() {
    rc::Booster b;
    b.dry = 135031.770695;
    b.isp_sl = 311.0;
    b.isp_vac = 340.0;
    b.liftoff_rated_thrust = 1.4 * 2888676.2378740003 * rc::kG0;
    return b;
}

// t = 0 (ECI = ECEF): height above the ellipsoid point below `base`, ground velocity (east, up).
rc::Y state_above(const Vec3& base, double height, double v_east, double v_up, double mass) {
    const auto g = ecef_to_geodetic(base);
    const Vec3 up{std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
    const Vec3 east{-std::sin(g.lon), std::cos(g.lon), 0.0};
    const Vec3 r = geodetic_to_ecef({g.lat, g.lon, height});
    const Vec3 v = east * v_east + up * v_up + cross(kOmega, r);
    return {r.x, r.y, r.z, v.x, v.y, v.z, mass, 0.0};
}

TEST(Phase20Environment, WindDriftsTheFallAndStopsAtTheCeiling) {
    const rc::Booster b = booster();
    const rc::Site s;
    const rc::Frames f = rc::make_frames(s);
    const rc::Y y = state_above(f.pad, 3000.0, 0.0, 0.0, b.dry);
    rc::Options calm;
    const rc::Impact i0 = rc::predict_impact(b, s, calm, 0.0, y);
    rc::Options windy;
    windy.env.wind_east = 10.0;
    const rc::Impact i1 = rc::predict_impact(b, s, windy, 0.0, y);
    ASSERT_TRUE(i0.found && i1.found);
    EXPECT_GT(i1.pad_e - i0.pad_e, 50.0);              // carried east by the wind
    EXPECT_LT(i1.pad_e - i0.pad_e, 10.0 * i1.t);       // never faster than the wind
    EXPECT_NEAR(i1.pad_n, i0.pad_n, 1.0);
    rc::Options capped = windy;
    capped.env.wind_ceiling = 0.0;  // wind only below 0 m (the ground event's last sub-step): none in effect
    const rc::Impact i2 = rc::predict_impact(b, s, capped, 0.0, y);
    EXPECT_NEAR(i2.t, i0.t, 1e-6);
    EXPECT_NEAR(i2.pad_e, i0.pad_e, 1e-4);
    EXPECT_NEAR(i2.pad_n, i0.pad_n, 1e-4);
}

TEST(Phase20Environment, DenserAirSlowsTheFall) {
    const rc::Booster b = booster();
    const rc::Site s;
    const rc::Y y = state_above(rc::make_frames(s).pad, 3000.0, 0.0, 0.0, b.dry);
    rc::Options thick;
    thick.env.density_scale = 1.3;
    const rc::Impact i0 = rc::predict_impact(b, s, {}, 0.0, y);
    const rc::Impact i1 = rc::predict_impact(b, s, thick, 0.0, y);
    EXPECT_GT(i1.t, i0.t);
    EXPECT_GT(i0.peak_q, 0.0);
}

TEST(Phase20Site, SiteIsTheNaturalImpactAndTheZoneIsUprange) {
    const rc::Booster b = booster();
    const rc::Site base;
    const rc::Frames f0 = rc::make_frames(base);
    const rc::Y y = state_above(f0.pad + f0.e * 100e3, 70e3, 800.0, -400.0, b.dry + 30000.0);
    const rc::DownrangeSite d = rc::downrange_site(b, base, 5000.0, {}, 0.0, y);
    ASSERT_TRUE(d.site.downrange());
    // The ballistic flight from the same state lands on the site.
    const rc::Impact i = rc::predict_impact(b, d.site, {}, 0.0, y);
    ASSERT_TRUE(i.found);
    EXPECT_LT(i.tower_distance, 1e-3);
    EXPECT_NEAR(i.t, d.natural.t, 1e-6);
    // The zone centre 5 km from the site, opposite the eastward ground track.
    EXPECT_NEAR(std::hypot(d.site.zone_e, d.site.zone_n), 5000.0, 1e-9);
    EXPECT_LT(d.site.zone_e, -4900.0);
    EXPECT_NEAR(d.track_azimuth_deg, 90.0, 5.0);
    const rc::Frames f = rc::make_frames(d.site);
    EXPECT_NEAR(i.zone_distance, 5000.0, 1.0);
    EXPECT_NEAR(ecef_to_geodetic(f.gate).h, 200.0, 1e-6);
    // The site comes from the nominal atmosphere: a dispersed one does not move it.
    rc::Options dispersed;
    dispersed.env.density_scale = 1.3;
    dispersed.env.wind_east = 10.0;
    const rc::DownrangeSite d2 = rc::downrange_site(b, base, 5000.0, dispersed, 0.0, y);
    EXPECT_TRUE(d2.site.site_lat_deg == d.site.site_lat_deg && d2.site.site_lon_deg == d.site.site_lon_deg);
}

TEST(Phase20Site, InconsistentGeometryIsRefused) {
    rc::Site s;
    s.site_lat_deg = 28.5;
    s.site_lon_deg = 9.0;
    s.zone_e = -5000.0;
    s.zone_n = 0.0;
    s.validate();  // 5 km - 1 km > 2 km: consistent
    s.keepout_radius = 4500.0;
    bool threw = false;
    try {
        s.validate();
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
    rc::Site half = rc::Site{};
    half.site_lat_deg = 28.5;  // longitude missing
    threw = false;
    try {
        half.validate();
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}

TEST(Phase20Entry, Full_SteeredEntryNeverExceedsItsTiltAndReportsInfeasibility) {
    rc::Booster b = booster();
    const rc::Site base;
    const rc::Frames f0 = rc::make_frames(base);
    const rc::Y y = state_above(f0.pad + f0.e * 100e3, 70e3, 300.0, -150.0, b.dry + 30000.0);
    const rc::DownrangeSite d = rc::downrange_site(b, base, 5000.0, {}, 0.0, y);
    rc::Guidance g;
    g.entry_tilt_max_deg = 15.0;
    rc::Options o;
    o.abort_enabled = false;
    const rc::Result r = rc::fly_return(b, d.site, {}, {}, g, o, 0.0, y, true, rc::Phase::EntryBurn);
    std::fprintf(stderr, "  entry %s: %s\n", r.entry.status.c_str(), r.entry.reason.c_str());
    EXPECT_TRUE(r.entry.status == "INFEASIBLE");
    EXPECT_TRUE(r.outcome != rc::Outcome::GateReached);
    EXPECT_LE(r.entry.max_tilt_cmd_deg, 15.0 + 1e-9);
    EXPECT_GT(r.entry.max_tilt_cmd_deg, 0.0);
    EXPECT_GT(r.propellant_left, 0.0);
    EXPECT_NEAR(r.entry.propellant_used, r.propellant_start - r.propellant_left, 1e-6);
}

}  // namespace
