// DC-4b (docs/specs/DC4_ORBITAL_REFUELLING.md, DC4-04): the rendezvous. The closed forms (Hohmann, phasing) and the
// independent J2 replay are in python/tests/test_dc4b.py.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "orbit/constants.hpp"
#include "orbit/rendezvous.hpp"

namespace {

using vtvl::core::Vec3;
namespace o = vtvl::orbit;
namespace rv = vtvl::orbit::rendezvous;
constexpr double kPi = 3.14159265358979323846;

o::State circular(double alt, double u_deg) {   // 28.5 deg, node 10 deg
    const double r = o::earth::kRadius + alt, v = std::sqrt(o::earth::kMu / r);
    const double i = 28.5 * kPi / 180.0, n = 10.0 * kPi / 180.0, u = u_deg * kPi / 180.0;
    const Vec3 p{std::cos(n) * std::cos(u) - std::sin(n) * std::sin(u) * std::cos(i),
                 std::sin(n) * std::cos(u) + std::cos(n) * std::sin(u) * std::cos(i), std::sin(u) * std::sin(i)};
    const Vec3 q{-std::cos(n) * std::sin(u) - std::sin(n) * std::cos(u) * std::cos(i),
                 -std::sin(n) * std::sin(u) + std::cos(n) * std::cos(u) * std::cos(i), std::cos(u) * std::sin(i)};
    return {p * r, q * v};
}

// The Clohessy-Wiltshire solution (x radial, y along-track, z normal).
Vec3 cw(const Vec3& p0, const Vec3& v0, double n, double t) {
    const double c = std::cos(n * t), s = std::sin(n * t);
    return {(4.0 - 3.0 * c) * p0.x + s / n * v0.x + 2.0 * (1.0 - c) / n * v0.y,
            6.0 * (s - n * t) * p0.x + p0.y - 2.0 * (1.0 - c) / n * v0.x + (4.0 * s - 3.0 * n * t) / n * v0.y,
            c * p0.z + s / n * v0.z};
}

}  // namespace

TEST(DC4Rendezvous, HcwImpulseReachesItsTargetInTheCwSolution) {
    const double n = 1.18e-3, T = 0.37 * 2.0 * kPi / n;
    const Vec3 p0{120.0, -900.0, 30.0}, v0{0.1, -0.05, 0.02}, p1{0.0, -50.0, 0.0};
    const Vec3 dv = rv::hcw_first_impulse(p0, v0, p1, n, T);
    const Vec3 e = cw(p0, v0 + dv, n, T) - p1;
    EXPECT_NEAR(e.x, 0.0, 1e-9);
    EXPECT_NEAR(e.y, 0.0, 1e-9);
    EXPECT_NEAR(e.z, 0.0, 1e-9);
}

TEST(DC4Rendezvous, RelativeFrameIsRadialAlongTrackNormal) {
    const o::State t = circular(200e3, 40.0);
    Vec3 p, v;
    rv::relative_lvlh(t, t, p, v);
    EXPECT_NEAR(norm(p) + norm(v), 0.0, 1e-12);
    const o::State ahead = circular(200e3, 40.01);   // a little further along the orbit
    rv::relative_lvlh(t, ahead, p, v);
    EXPECT_TRUE(p.y > 0.0 && std::abs(p.z) < 1e-6 && std::abs(p.x) < 0.01 * p.y);
    EXPECT_NEAR(norm(v), 0.0, 1e-6);                  // same circular orbit: at rest in the rotating frame
}

TEST(DC4Rendezvous, PointMassRendezvousDocksAndIsDeterministic) {
    o::GravityModel g;
    g.kind = o::Gravity::PointMass;
    o::IntegrationOptions io;
    io.rtol = 1e-11;
    io.atol = 1e-6;
    const auto a = rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, rv::Plan{}, rv::Docking{}, g, io);
    const auto b = rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, rv::Plan{}, rv::Docking{}, g, io);
    EXPECT_TRUE(a.ok && a.docking_ok);
    EXPECT_TRUE(a.contact_speed < 1e-9 && a.lateral_offset < 1e-3);
    EXPECT_NEAR(a.mass_end, b.mass_end, 0.0);
    EXPECT_NEAR(a.wait_s, b.wait_s, 0.0);
    EXPECT_TRUE(a.mass_end < 166000.0 && a.propellant > 0.0);
    double m = 166000.0;
    for (const auto& x : a.burns) m *= std::exp(-norm(x.dv) / (9.80665 * 375.0));
    EXPECT_NEAR(a.mass_end, m, 1e-6);
}

TEST(DC4Rendezvous, InvalidInputsAreRefused) {
    o::GravityModel g;
    o::IntegrationOptions io;
    rv::Plan p;
    p.closing_orbits = 0.0;
    bool threw = false;
    try {
        (void)rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 1.0, p, rv::Docking{}, g, io);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}
