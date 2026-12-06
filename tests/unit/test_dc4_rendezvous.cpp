// DC-4b (docs/specs/DC4_ORBITAL_REFUELLING.md, DC4-04): the rendezvous. The closed forms (Hohmann, phasing) and the
// independent J2 replay are in python/tests/test_dc4b.py.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "orbit/constants.hpp"
#include "orbit/propagator.hpp"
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

// DC-4b final approach (docs/specs/DC4B_FINAL_APPROACH.md, FA-06): the closing stops at the standoff, the pulsed
// approach reaches contact at its speed (not braked), on the line; the plan without a standoff is DC-4b's.
TEST(DC4Rendezvous, FinalApproachReachesContactAtItsSpeedOnTheLine) {
    o::GravityModel g;
    g.kind = o::Gravity::PointMass;
    o::IntegrationOptions io;
    io.rtol = 1e-11;
    io.atol = 1e-6;
    rv::Plan p;
    p.standoff = 20.0;
    p.approach_speed = 0.05;
    p.pulse_s = 10.0;
    const auto a = rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, p, rv::Docking{}, g, io);
    const auto base = rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, rv::Plan{}, rv::Docking{}, g, io);
    EXPECT_TRUE(a.ok && a.docking_ok && a.final_approach && !base.final_approach);
    EXPECT_NEAR(a.contact_speed, 0.05, 1e-3);                    // arrives at the approach speed
    EXPECT_NEAR(a.approach_speed, a.contact_speed, 0.0);
    EXPECT_NEAR(a.approach_pulses, 40, 0);
    EXPECT_NEAR(a.approach_s, 400.0, 1e-9);
    EXPECT_NEAR(a.t_contact - base.t_contact, 400.0, 1e-6);    // the same closing, then 400 s on the line
    EXPECT_TRUE(a.lateral_offset < 1e-3 && a.approach_max_lateral < 0.05);
    EXPECT_TRUE(a.approach_dv > 0.0 && a.approach_dv < 0.2);
    double m = 166000.0;
    for (const auto& x : a.burns) m *= std::exp(-norm(x.dv) / (9.80665 * 375.0));
    EXPECT_NEAR(a.mass_end, m, 1e-6);
}

TEST(DC4Rendezvous, InvalidFinalApproachIsRefused) {
    o::GravityModel g;
    g.kind = o::Gravity::PointMass;
    o::IntegrationOptions io;
    int refused = 0;
    const auto attempt = [&](double standoff, double speed, double pulse) {
        rv::Plan p;
        p.standoff = standoff;
        p.approach_speed = speed;
        p.pulse_s = pulse;
        try {
            (void)rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, p, rv::Docking{}, g, io);
        } catch (const std::invalid_argument&) {
            ++refused;
        }
    };
    attempt(-1.0, 0.05, 10.0);    // negative standoff
    attempt(20.0, 0.0, 10.0);     // no speed
    attempt(20.0, 0.2, 10.0);     // above the 0.10 m/s criterion
    attempt(20.0, 0.05, 0.0);     // no pulse interval
    attempt(2000.0, 0.05, 10.0);  // beyond the hold point
    EXPECT_NEAR(refused, 5, 0);
}

// DC-4b targeted raise (docs/specs/DC4B_TARGETED_RAISE.md, TR-A1, TR-05 a): in a point-mass field the Hohmann raise
// is already exact, so the solved raise equals it (the correction and the wait's change are about zero) and the
// tanker arrives on the hold point; the option off is DC-4b's.
TEST(DC4Rendezvous, TargetedRaiseEqualsTheHohmannInAPointMassField) {
    o::GravityModel g;
    g.kind = o::Gravity::PointMass;
    o::IntegrationOptions io;
    io.rtol = 1e-11;
    io.atol = 1e-6;
    rv::Plan p;
    p.targeted_raise = true;
    const auto a = rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, p, rv::Docking{}, g, io);
    const auto base = rv::fly(circular(200e3, 60.0), circular(200e3, 0.0), 166000.0, rv::Plan{}, rv::Docking{}, g, io);
    EXPECT_TRUE(a.ok && a.docking_ok && a.targeted_raise && !base.targeted_raise);
    EXPECT_LT(a.raise_correction, 1e-3);
    EXPECT_LT(std::abs(a.raise_wait_change_s), 1.0);
    EXPECT_LT(std::hypot(a.arrival_lvlh.x, a.arrival_lvlh.y + 1000.0), 1.0);
    EXPECT_NEAR(a.dv_total, base.dv_total, 1e-2);
}

// DRAG-01 (docs/specs/DC4_REFUELLING_LEFTOVERS.md): the exponential thermosphere, a sensitivity only.
o::GravityModel drag_model() {
    o::GravityModel g;
    g.kind = o::Gravity::PointMass;
    g.drag_bc = 1186.0;
    g.drag_rho_ref = 2.076e-9;
    g.drag_h_ref = 150e3;
    g.drag_scale = 50e3 / std::log(2.076e-9 / 2.541e-10);
    return g;
}

TEST(DC4Drag, AccelerationIsTheExponentialAirAgainstTheAirVelocity) {
    o::GravityModel g = drag_model();
    const Vec3 r{o::earth::kRadius + 200e3, 0.0, 0.0}, v{0.0, 7784.0, 0.0};
    const Vec3 a = o::drag_acceleration(g, r, v);
    const double va = 7784.0 - o::earth::kRotationRate * r.x;               // the co-rotating air
    EXPECT_NEAR(a.y, -0.5 * 2.541e-10 * va * va / 1186.0, 1e-12);           // 200 km is the second fit point
    EXPECT_NEAR(a.x, 0.0, 1e-15);
    EXPECT_NEAR(a.z, 0.0, 1e-15);
    g.drag_bc = 0.0;                                                       // off
    const Vec3 z = o::drag_acceleration(g, r, v);
    EXPECT_TRUE(z.x == 0.0 && z.y == 0.0 && z.z == 0.0);
}

TEST(DC4Drag, DecayRateMatchesTheCircularOrbitFormula) {
    // da/dt = -rho sqrt(mu a) (1 - w/n)^2 / bc for a circular equatorial orbit in co-rotating air (to first order).
    const o::GravityModel g = drag_model();
    const double a0 = o::earth::kRadius + 170e3, v0 = std::sqrt(o::earth::kMu / a0);
    const o::State s0{{a0, 0.0, 0.0}, {0.0, v0, 0.0}};
    o::IntegrationOptions opt;
    const auto res = o::propagate(s0, 0.0, 86400.0, g, opt);
    ASSERT_TRUE(res.ok);
    const o::State& s1 = res.state;
    const double e = 0.5 * (s1.v.x * s1.v.x + s1.v.y * s1.v.y + s1.v.z * s1.v.z) -
                     o::earth::kMu / std::sqrt(s1.r.x * s1.r.x + s1.r.y * s1.r.y + s1.r.z * s1.r.z);
    const double a1 = -o::earth::kMu / (2.0 * e);
    const double n = v0 / a0, f = 1.0 - o::earth::kRotationRate / n;
    const double rho = g.drag_rho_ref * std::exp(-(170e3 - g.drag_h_ref) / g.drag_scale);
    const double rate = rho * std::sqrt(o::earth::kMu * a0) * f * f / g.drag_bc;   // m/s at 170 km
    EXPECT_NEAR((a0 - a1) / 86400.0, rate, 0.15 * rate);   // the rate rises as the orbit sinks: within 15 % over a day
    EXPECT_GT(a0 - a1, 1e3);                                 // kilometres a day at 170 km
}

TEST(DC4Drag, DecayBelow100KmIsRefused) {
    const o::GravityModel g = drag_model();
    bool refused = false;
    try {
        (void)o::drag_acceleration(g, {o::earth::kRadius + 90e3, 0.0, 0.0}, {0.0, 7800.0, 0.0});
    } catch (const std::runtime_error&) {
        refused = true;
    }
    EXPECT_TRUE(refused);
}

// DRAG-04 (docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md): the target's own ballistic coefficient. Without drag it changes
// nothing; with drag the target's coast uses it (its end differs); a negative value is refused.
TEST(DC4Drag, TargetHasItsOwnBallisticCoefficient) {
    o::GravityModel g = drag_model();
    o::IntegrationOptions io;
    io.rtol = 1e-11;
    io.atol = 1e-6;
    rv::Plan p;
    const auto same = rv::fly(circular(200e3, 25.0), circular(200e3, 0.0), 166000.0, p, rv::Docking{}, g, io);
    rv::Plan q = p;
    q.target_drag_bc = 0.5 * g.drag_bc;
    const auto own = rv::fly(circular(200e3, 25.0), circular(200e3, 0.0), 166000.0, q, rv::Docking{}, g, io);
    ASSERT_TRUE(same.docking_ok && own.docking_ok);
    const Vec3 d = own.target_end.r - same.target_end.r;
    EXPECT_GT(std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z), 1.0);
    o::GravityModel nodrag;
    nodrag.kind = o::Gravity::PointMass;
    const auto a = rv::fly(circular(200e3, 25.0), circular(200e3, 0.0), 166000.0, p, rv::Docking{}, nodrag, io);
    const auto b = rv::fly(circular(200e3, 25.0), circular(200e3, 0.0), 166000.0, q, rv::Docking{}, nodrag, io);
    EXPECT_TRUE(a.target_end.r.x == b.target_end.r.x && a.t_contact == b.t_contact);
    rv::Plan bad = p;
    bad.target_drag_bc = -1.0;
    bool threw = false;
    try {
        (void)rv::fly(circular(200e3, 25.0), circular(200e3, 0.0), 166000.0, bad, rv::Docking{}, g, io);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}
