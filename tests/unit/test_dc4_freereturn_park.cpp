// DC-4a (docs/specs/DC4_ORBITAL_REFUELLING.md, DC4-02): the free-return design from a given parking orbit
// (inclination and node) instead of the Moon's plane. Python reference: python/tests/test_dc4_budget.py.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <numbers>
#include <string>

#include "orbit/freereturn.hpp"
#include "orbit/time.hpp"

namespace {

using vtvl::core::Vec3;
namespace fr = vtvl::orbit::freereturn;
namespace ts = vtvl::orbit::timescale;
constexpr double kDeg = std::numbers::pi / 180.0;

fr::Spec spec_at(int y, int m, int d) {
    fr::Spec s;
    s.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc({y, m, d, 0, 0, 0.0}));
    return s;
}

}  // namespace

TEST(DC4ParkOrbit, NormalIsUnitAndHasTheInclination) {
    for (double i : {1.0, 28.5, 51.6, 97.0}) {
        for (double o : {0.0, 45.0, 200.0, 359.0}) {
            const Vec3 n = fr::orbit_normal(i, o);
            EXPECT_NEAR(vtvl::core::norm(n), 1.0, 1e-15);
            EXPECT_NEAR(std::acos(n.z) / kDeg, i, 1e-12);
            // The ascending node direction (cos O, sin O, 0) lies in the plane.
            EXPECT_NEAR(n.x * std::cos(o * kDeg) + n.y * std::sin(o * kDeg), 0.0, 1e-15);
        }
    }
}

TEST(DC4ParkOrbit, NodesContainingADirectionPutItInThePlane) {
    const Vec3 m = vtvl::core::normalized(Vec3{0.3, -0.8, 0.35});   // declination about 21 deg
    const auto nodes = fr::raans_containing(28.5, m);
    ASSERT_EQ(nodes.size(), 2U);
    for (double o : nodes) {
        EXPECT_GE(o, 0.0);
        EXPECT_LT(o, 360.0);
        EXPECT_NEAR(vtvl::core::dot(fr::orbit_normal(28.5, o), m), 0.0, 1e-14);
    }
    // A declination above the inclination: no plane of that inclination contains it.
    EXPECT_TRUE(fr::raans_containing(10.0, m).empty());
    // In the equator: the two nodes are the direction itself and its opposite.
    const auto eq = fr::raans_containing(28.5, Vec3{0.0, 1.0, 0.0});
    ASSERT_EQ(eq.size(), 2U);
    EXPECT_NEAR(eq[0], 90.0, 1e-12);
    EXPECT_NEAR(eq[1], 270.0, 1e-12);
}

TEST(DC4ParkOrbit, BadParkingOrbitIsRefused) {
    fr::Spec s = spec_at(2027, 1, 10);
    s.park_given = true;
    s.park_inclination_deg = 0.0;
    EXPECT_FALSE(fr::design(s).converged);
    s.park_inclination_deg = 28.5;
    s.tli_lead_deg = 0.0;
    const fr::Design d = fr::design(s);
    EXPECT_FALSE(d.converged);
    EXPECT_TRUE(d.message.find("parking orbit") != std::string::npos);
}

// The given orbit placed in the Moon's plane (its inclination and node from the Phase 13 design) reproduces the
// Phase 13 design: the new mode changes only the geometry.
// The `converged` flag is reported, not required (owner, 2026-11-29). The final Newton tolerance (1e-7 deg on the
// entry angle) sits at the trajectory's numerical noise floor: a 1e-13 deg change of the orbit flips the flag on
// Linux, and MSVC's rounding failed it, while the injection agreed to 3e-8 m/s (DC4A report, section 2). The
// targets are checked as the Phase 13 test checks them, and the result must equal Phase 13's.
TEST(DC4ParkOrbit, MoonPlaneOrbitReproducesPhase13) {
    const fr::Spec spec = spec_at(2027, 1, 10);
    const fr::Design p13 = fr::design(spec);
    ASSERT_TRUE(p13.converged);
    const Vec3 h = vtvl::core::normalized(vtvl::core::cross(p13.park.r, p13.park.v));
    fr::Spec g = spec;
    g.park_given = true;
    g.park_inclination_deg = std::acos(h.z) / kDeg;
    g.park_raan_deg = std::atan2(h.x, -h.y) / kDeg;
    g.tli_lead_deg = 170.0;
    const fr::Design d = fr::design(g);
    std::printf("DC4ParkOrbit: converged %s (%s)\n", d.converged ? "true" : "false", d.message.c_str());
    EXPECT_NEAR(vtvl::core::norm(d.park.r - p13.park.r), 0.0, 1e-3);
    EXPECT_NEAR(vtvl::core::norm(d.park.v - p13.park.v), 0.0, 1e-6);
    EXPECT_NEAR(vtvl::core::norm(d.dv - p13.dv), 0.0, 1e-4);
    const auto& a = d.analysis;
    EXPECT_NEAR(a.perilune.altitude, g.perilune_altitude, 1.0);
    EXPECT_NEAR(a.perilune.out_of_plane, 0.0, 1.0);
    ASSERT_TRUE(a.entry.reached);
    EXPECT_NEAR(a.entry.fpa_deg, g.entry_fpa_deg, 1e-6);
    // The node solver finds the Moon's own node among the planes containing its first-guess arrival.
    const auto nodes = fr::raans_containing(g.park_inclination_deg, fr::moon_first_guess(spec));
    ASSERT_TRUE(!nodes.empty());
    double best = 360.0;
    for (double o : nodes) best = std::min(best, std::abs(std::remainder(o - g.park_raan_deg, 360.0)));
    EXPECT_LT(best, 1e-6);
}

// DC-5a (docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-02): the TLI designed from a given state.
TEST(DC5GivenState, Phase13ParkingStateReproducesPhase13Exactly) {
    const fr::Spec spec = spec_at(2027, 1, 10);
    const fr::Design p13 = fr::design(spec);
    ASSERT_TRUE(p13.converged);
    fr::Spec g = spec;
    g.state_given = true;
    g.tli_state = p13.park;
    const fr::Design d = fr::design(g);
    // Same state, same steps: the same numbers, bit for bit.
    EXPECT_TRUE(d.converged == p13.converged);
    EXPECT_TRUE(d.dv.x == p13.dv.x);
    EXPECT_TRUE(d.dv.y == p13.dv.y);
    EXPECT_TRUE(d.dv.z == p13.dv.z);
    EXPECT_NEAR(d.park_inclination_deg, p13.park_inclination_deg, 1e-9);
}

TEST(DC5GivenState, BadStatesAreRefused) {
    fr::Spec g = spec_at(2027, 1, 10);
    g.state_given = true;
    g.tli_state = {{1000.0, 0.0, 0.0}, {0.0, 7800.0, 0.0}};   // inside the Earth
    fr::Design d = fr::design(g);
    EXPECT_FALSE(d.converged);
    EXPECT_TRUE(d.message.find("TLI state") != std::string::npos);
    g.tli_state = {{6.578e6, 0.0, 0.0}, {0.0, 7784.0, 0.0}};
    g.park_given = true;
    g.park_inclination_deg = 28.5;
    d = fr::design(g);
    EXPECT_FALSE(d.converged);
    EXPECT_TRUE(d.message.find("exclude") != std::string::npos);
}
