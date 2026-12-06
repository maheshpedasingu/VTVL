// DC-6c (docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md, DC6-05, DC6-08): the terminal descent. The independent
// SciPy integration of the fall and the replay of the flip and burn are in python/tests/test_dc6c.py.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include "orbit/constants.hpp"
#include "orbit/descent.hpp"
#include "orbit/frames.hpp"
#include "world/atmosphere.hpp"

namespace {

using vtvl::core::Vec3;
namespace dc = vtvl::orbit::descent;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kOmega = vtvl::orbit::earth::kRotationRate;

// A hand-over at 25 km over (28.5 N, lon_deg), at Earth rotation angle 0 (ECI = ECEF at t = 0): ground speed
// 550 m/s heading east, 30 deg below the horizon, 65 t (the DC-6b hand-over's size).
dc::Y handover(double lon_deg) {
    const vtvl::orbit::Geodetic g{28.5 * kDeg, lon_deg * kDeg, 25e3};
    const Vec3 r = vtvl::orbit::geodetic_to_ecef(g);
    const Vec3 e{-std::sin(g.lon), std::cos(g.lon), 0.0};
    const Vec3 u{std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
    const Vec3 w = (e * std::cos(30.0 * kDeg) - u * std::sin(30.0 * kDeg)) * 550.0;
    const Vec3 v = w + cross(Vec3{0.0, 0.0, kOmega}, r);
    return {r.x, r.y, r.z, v.x, v.y, v.z, 65000.0, 0.0};
}

// The site whose tower base is under the end of the fall (so the landing burn needs no divert).
dc::Site site_under_fall(const dc::Y& y0) {
    const auto f = dc::fly({}, {}, {}, {}, {}, 0.0, y0, true);
    const double th = kOmega * f.fall_time;
    const Vec3 r{f.y_end[0], f.y_end[1], f.y_end[2]};
    const Vec3 ecef{std::cos(th) * r.x + std::sin(th) * r.y, -std::sin(th) * r.x + std::cos(th) * r.y, r.z};
    const auto g = vtvl::orbit::ecef_to_geodetic(ecef);
    dc::Site s;
    s.lat_deg = g.lat / kDeg;
    s.lon_deg = g.lon / kDeg;
    return s;
}

}  // namespace

TEST(DC6Descent, AreaIsBroadsideOrEnginesFirst) {
    const dc::Vehicle v;
    EXPECT_NEAR(v.area(1.0, 0.0), 52.0 * 9.0, 1e-12);
    EXPECT_NEAR(v.area(0.0, 1.0), std::numbers::pi * 81.0 / 4.0, 1e-12);
}

TEST(DC6Descent, BellyFirstFallEndsNearItsTerminalSpeed) {
    // At the flip height the drag of the broadside body nearly balances the weight: speed close to
    // sqrt(2 m g / (rho Cd L D)), the horizontal speed bled off.
    const auto y0 = handover(0.0);
    const auto f = dc::fly({}, {}, {}, {}, {}, 0.0, y0, true);
    EXPECT_NEAR(f.flip_start.height, 1500.0, 1e-3);
    const auto at = vtvl::world::ussa1976_state(1500.0, 6356766.0);
    const double vt = std::sqrt(2.0 * 65000.0 * 9.79 / (at.density_kg_m3 * 1.0 * 52.0 * 9.0));
    const double vs = std::hypot(std::hypot(f.flip_start.vel.x, f.flip_start.vel.y), f.flip_start.vel.z);
    EXPECT_NEAR(vs, vt, 0.02 * vt);
    EXPECT_LT(std::hypot(f.flip_start.vel.x, f.flip_start.vel.y), 1.0);
    EXPECT_NEAR(f.mass_end, 65000.0, 0.0);   // no thrust in the fall
}

TEST(DC6Descent, FlipAndBurnReachTheGateWithinTheTurnRate) {
    const auto y0 = handover(0.0);
    const dc::Site s = site_under_fall(y0);
    const auto r = dc::fly({}, s, {}, {}, {}, 0.0, y0, false, true);
    ASSERT_TRUE(r.outcome == dc::Outcome::GateReached);
    for (const auto& g : r.gate) EXPECT_TRUE(g.pass);
    EXPECT_LE(r.max_turn_deg_per_step, 20.0 * 0.1 + 1e-9);   // 20 deg/s at the 0.1 s guidance step
    EXPECT_NEAR(r.flip_time, 90.0 / 20.0, 1.0);               // a quarter turn at 20 deg/s, within the tolerance
    EXPECT_GT(r.flip_propellant, 0.0);                        // minimum throttle during the flip
    EXPECT_GT(r.propellant_left, 0.0);
    EXPECT_GT(r.tgo_feasible, 0);
    // The mass equation and the ideal dv: the burn's ideal dv lies between the rocket equation at the vacuum Isp and
    // at the sea-level one, for the propellant it used.
    const double m1 = r.mass_end, m0 = m1 + r.burn_propellant;
    EXPECT_GT(r.burn_ideal_dv, 330.0 * dc::kG0 * std::log(m0 / m1) - 1e-6);
    EXPECT_LT(r.burn_ideal_dv, 375.0 * dc::kG0 * std::log(m0 / m1) + 1e-6);
    // Segments are contiguous, in phase order.
    ASSERT_TRUE(!r.segments.empty());
    for (std::size_t k = 1; k < r.segments.size(); ++k) {
        EXPECT_NEAR(r.segments[k].t, r.segments[k - 1].t_end, 0.0);
        EXPECT_GE(static_cast<int>(r.segments[k].phase), static_cast<int>(r.segments[k - 1].phase));
    }
}

TEST(DC6Descent, FarDivertIsReportedNotForced) {
    // The tower 5 km from the end of the fall: no time to go reaches the gate, and the outcome says so.
    const auto y0 = handover(0.0);
    dc::Site s = site_under_fall(y0);
    s.lat_deg += 5000.0 / 6.37e6 / kDeg;
    const auto r = dc::fly({}, s, {}, {}, {}, 0.0, y0);
    EXPECT_TRUE(r.outcome != dc::Outcome::GateReached);
    EXPECT_TRUE(r.tgo_feasible == 0);
    EXPECT_FALSE(r.reason.empty());
}

TEST(DC6Descent, DeterministicAndInvalidInputsRefused) {
    const auto y0 = handover(0.0);
    const dc::Site s = site_under_fall(y0);
    const auto a = dc::fly({}, s, {}, {}, {}, 0.0, y0);
    const auto b = dc::fly({}, s, {}, {}, {}, 0.0, y0);
    for (std::size_t k = 0; k < 8; ++k) EXPECT_NEAR(a.y_end[k], b.y_end[k], 0.0);
    dc::Vehicle bad;
    bad.throttle_min = 1.2;
    const auto refused = [](auto&& f) {
        try {
            f();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    EXPECT_TRUE(refused([&] { (void)dc::fly(bad, s, {}, {}, {}, 0.0, y0); }));
    dc::Plan p;
    p.flip_height = 30e3;   // above the hand-over
    EXPECT_TRUE(refused([&] { (void)dc::fly({}, s, {}, p, {}, 0.0, y0); }));
    dc::Y y = y0;
    y[6] = 0.0;
    EXPECT_TRUE(refused([&] { (void)dc::fly({}, s, {}, {}, {}, 0.0, y); }));
}

TEST(DC6Descent, BurnCanEndMovingDownAtTheGate) {
    // Propellant study after DC-6d: the ZEM/ZEV target velocity at the gate (here 2.5 m/s down, DC-1's own gate value).
    const auto y0 = handover(0.0);
    dc::Site s = site_under_fall(y0);
    s.gate_velocity = {0.0, 0.0, -2.5};
    const auto r = dc::fly({}, s, {}, {}, {}, 0.0, y0);
    ASSERT_TRUE(r.outcome == dc::Outcome::GateReached);
    // The time-to-go search keeps the most propellant inside the S-08 box, so the end velocity lies anywhere in the
    // box, not exactly on the target: it is moving down, within 5 m/s, and nearly vertical.
    EXPECT_TRUE(r.end.vel.z < 0.0 && r.end.vel.z >= -5.0);
    EXPECT_TRUE(std::hypot(r.end.vel.x, r.end.vel.y) <= 2.0);
    const auto rest = dc::fly({}, site_under_fall(y0), {}, {}, {}, 0.0, y0);
    EXPECT_TRUE(r.propellant_left >= rest.propellant_left - 1.0);   // arriving moving costs no more than arriving at rest
}

TEST(DC6Descent, SettleEndsUprightAndAtRestAtTheGate) {
    // DC6-06-A2 (the hand-over study after DC-6e): the burn aims 30 m above the gate, then the settle segment brings the
    // vehicle to rest at the gate with the thrust within 2 deg of vertical, ending inside its box (0.5 m, 0.2/0.3 m/s, 1 deg).
    const auto y0 = handover(0.0);
    const dc::Site s = site_under_fall(y0);
    dc::Plan p;
    p.settle.height = 30.0;
    p.settle.max_tilt_deg = 2.0;
    p.settle.tol_horizontal_position = 0.5;
    p.settle.tol_vertical_position = 0.5;
    p.settle.tol_horizontal_speed = 0.2;
    p.settle.tol_vertical_speed = 0.3;
    p.settle.tol_tilt_deg = 1.0;
    const auto r = dc::fly({}, s, {}, p, {}, 0.0, y0, false, true);
    ASSERT_TRUE(r.outcome == dc::Outcome::GateReached);
    EXPECT_TRUE(r.settle_feasible > 0 && r.settle_tgo > 0.0 && r.settle_propellant > 0.0);
    // the burn ended near the aim point 30 m above the gate; the settle at the gate itself
    EXPECT_NEAR(r.burn_end.pos.z, s.gate_height + 30.0, 5.0);
    EXPECT_NEAR(r.end.pos.z, s.gate_height, 0.5);
    EXPECT_TRUE(std::hypot(r.end.vel.x, r.end.vel.y) <= 0.2 && std::abs(r.end.vel.z) <= 0.3);
    EXPECT_TRUE(std::acos(std::min(1.0, r.axis_end.z)) / kDeg <= 1.0);
    bool settle_seg = false;
    for (const auto& sg : r.segments) settle_seg = settle_seg || sg.phase == dc::Phase::Settle;
    EXPECT_TRUE(settle_seg);
    EXPECT_TRUE(std::string(dc::to_string(dc::Phase::Settle)) == "settle");
    // off by default: the same flight as before, no settle
    const auto off = dc::fly({}, s, {}, {}, {}, 0.0, y0);
    EXPECT_TRUE(off.settle_tgo == 0.0 && off.settle_propellant == 0.0);
    EXPECT_TRUE(off.propellant_left > r.propellant_left);   // the settle costs propellant
    // invalid settle values are refused
    dc::Plan bad = p;
    bad.settle.max_tilt_deg = 0.0;
    bool threw = false;
    try {
        (void)dc::fly({}, s, {}, bad, {}, 0.0, y0);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}

TEST(DC6Descent, TimeToGoFloorLeavesTheFlightUnchangedWhenOffAndIsRefusedNegative) {
    // DC6-06-A3: the settle law's least time to go (1 s in DC-6e). With the floor at 0 the flight is DC6-06-A2's exactly;
    // with 1 s it still ends upright at rest at the gate; a negative floor is refused. The burn's floor (a sensitivity
    // of the same study, off) behaves the same way.
    const auto y0 = handover(0.0);
    const dc::Site s = site_under_fall(y0);
    dc::Plan p;
    p.settle.height = 30.0;
    p.settle.max_tilt_deg = 2.0;
    p.settle.tol_horizontal_position = 0.5;
    p.settle.tol_vertical_position = 0.5;
    p.settle.tol_horizontal_speed = 0.2;
    p.settle.tol_vertical_speed = 0.3;
    p.settle.tol_tilt_deg = 1.0;
    const auto a = dc::fly({}, s, {}, p, {}, 0.0, y0);
    dc::Plan q = p;
    q.settle.tgo_floor_s = 0.0;
    q.burn_tgo_floor_s = 0.0;
    const auto b = dc::fly({}, s, {}, q, {}, 0.0, y0);
    EXPECT_TRUE(a.end.t == b.end.t && a.propellant_left == b.propellant_left);   // 0 = off: identical
    dc::Plan f = p;
    f.settle.tgo_floor_s = 1.0;
    const auto r = dc::fly({}, s, {}, f, {}, 0.0, y0);
    ASSERT_TRUE(r.outcome == dc::Outcome::GateReached);
    EXPECT_TRUE(std::acos(std::min(1.0, r.axis_end.z)) / kDeg <= 1.0);
    EXPECT_TRUE(std::hypot(r.end.vel.x, r.end.vel.y) <= 0.2 && std::abs(r.end.vel.z) <= 0.3);
    for (auto bad : {-1.0}) {
        dc::Plan x = f;
        x.settle.tgo_floor_s = bad;
        dc::Plan y = f;
        y.burn_tgo_floor_s = bad;
        bool tx = false, ty = false;
        try {
            (void)dc::fly({}, s, {}, x, {}, 0.0, y0);
        } catch (const std::invalid_argument&) {
            tx = true;
        }
        try {
            (void)dc::fly({}, s, {}, y, {}, 0.0, y0);
        } catch (const std::invalid_argument&) {
            ty = true;
        }
        EXPECT_TRUE(tx && ty);
    }
}

TEST(DC6Descent, UprightFirstIsOffByDefaultAndStillSettles) {
    // The settle study's `upright_first` (a sensitivity, off): the default leaves the flight unchanged; on, the settle
    // first turns upright at minimum throttle and still ends inside its box in this synthetic case.
    const auto y0 = handover(0.0);
    const dc::Site s = site_under_fall(y0);
    dc::Plan p;
    p.settle.height = 30.0;
    p.settle.max_tilt_deg = 2.0;
    p.settle.tol_horizontal_position = 0.5;
    p.settle.tol_vertical_position = 0.5;
    p.settle.tol_horizontal_speed = 0.2;
    p.settle.tol_vertical_speed = 0.3;
    p.settle.tol_tilt_deg = 1.0;
    p.settle.tgo_floor_s = 1.0;
    EXPECT_TRUE(!p.settle.upright_first);
    dc::Plan u = p;
    u.settle.upright_first = true;
    const auto r = dc::fly({}, s, {}, u, {}, 0.0, y0);
    ASSERT_TRUE(r.outcome == dc::Outcome::GateReached);
    EXPECT_TRUE(std::acos(std::min(1.0, r.axis_end.z)) / kDeg <= 1.0);
}

TEST(DC6Descent, TerminalVerticalLawsEndUprightAndAreOffByDefault) {
    // DC6-06-A4 (the catch-rate study of 2026-12-05): the burn and settle laws in their terminal-acceleration form
    // (a = 12 ZEM/tgo^2 - 6 ZEV/tgo - g) end with the thrust vertical. Off by default (DC-6c/6d unchanged); on, the
    // settle ends inside its box, the vehicle within 0.5 deg of upright, and the burn hands over less tilted than the
    // ZEM/ZEV burn does.
    const auto y0 = handover(0.0);
    const dc::Site s = site_under_fall(y0);
    dc::Plan p;
    EXPECT_TRUE(!p.burn_terminal_vertical && !p.settle.terminal_vertical);
    p.settle.height = 30.0;
    p.settle.max_tilt_deg = 2.0;
    p.settle.tol_horizontal_position = 0.5;
    p.settle.tol_vertical_position = 0.5;
    p.settle.tol_horizontal_speed = 0.2;
    p.settle.tol_vertical_speed = 0.3;
    p.settle.tol_tilt_deg = 1.0;
    p.settle.tgo_floor_s = 1.0;
    const auto zz = dc::fly({}, s, {}, p, {}, 0.0, y0, false, true);
    dc::Plan t = p;
    t.burn_terminal_vertical = true;
    t.settle.terminal_vertical = true;
    const auto r = dc::fly({}, s, {}, t, {}, 0.0, y0, false, true);
    ASSERT_TRUE(r.outcome == dc::Outcome::GateReached);
    EXPECT_TRUE(std::acos(std::min(1.0, r.axis_end.z)) / kDeg <= 0.5);
    EXPECT_TRUE(std::hypot(r.end.vel.x, r.end.vel.y) <= 0.2 && std::abs(r.end.vel.z) <= 0.3);
    // the last settle segment: the thrust along the local vertical (the law's end condition: no horizontal acceleration;
    // its magnitude is not g here, as the 1 s time-to-go floor and the end box leave a small vertical correction)
    const dc::Segment* last = nullptr;
    for (const auto& sg : r.segments)
        if (sg.phase == dc::Phase::Settle) last = &sg;
    ASSERT_TRUE(last != nullptr);
    const Vec3 r_end{r.y_end[0], r.y_end[1], r.y_end[2]};
    EXPECT_TRUE(std::acos(std::min(1.0, dot(last->b, normalized(r_end)))) / kDeg <= 0.5);
    // the burn's hand-over: the body axis at the burn's end (first settle segment) nearer upright than ZEM/ZEV's
    auto first_settle_tilt = [&](const dc::Result& x) {
        for (const auto& sg : x.segments)
            if (sg.phase == dc::Phase::Settle) {
                const Vec3 rr{x.y_end[0], x.y_end[1], x.y_end[2]};
                return std::acos(std::min(1.0, dot(sg.b, normalized(rr)))) / kDeg;
            }
        return 180.0;
    };
    EXPECT_TRUE(first_settle_tilt(r) < first_settle_tilt(zz));
}
