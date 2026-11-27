// Phase 19: booster return, 3-DoF (decisions H1, H2, S-08, P19-01 to P19-10).
//   - frames: pad ENU, tower and zone frames, ECI <-> ECEF and the Earth's rotation (regression);
//   - the thrust law (fractions of the liftoff-rated thrust, throttle limits, 4 g cap);
//   - the impact predictor (L4: a short drop against the analytical fall time);
//   - outcomes on small synthetic scenarios (HYPOTHETICAL test states, not the mission):
//       a landing burn that reaches the approach gate (every criterion with a positive margin),
//       the former 3 % landing thrust that cannot hover (reported, then an abort),
//       an abort that ends in the zone, and one that misses a smaller zone;
//   - the turn-rate limit on every logged segment, and invalid inputs;
//   - the library defaults equal config/recovery/expansion_recovery.toml.
// The mission-scale return (from the ascent's separation state) is tested from Python
// (python/tests/test_recovery.py), where the separation state comes from the ascent program.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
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

constexpr double kDeg = std::numbers::pi / 180.0;
const Vec3 kOmega{0.0, 0.0, earth::kRotationRate};

// The sized booster's values (config/vehicles/expansion_sized.toml; thrust = 1.4 x liftoff mass x g0).
rc::Booster booster(double landing_fraction) {
    rc::Booster b;
    b.dry = 135031.770695;
    b.isp_sl = 311.0;
    b.isp_vac = 340.0;
    b.liftoff_rated_thrust = 1.4 * 2888676.2378740003 * rc::kG0;
    b.landing_fraction = landing_fraction;
    return b;
}

// A state at t = 0 (ECI = ECEF): `height` above the ellipsoid point below `base` + offset east
// (along the base's local east), moving with the given ground velocity (local east, up).
rc::Y state_above(const Vec3& base_ecef, double height, double east_offset, double v_east, double v_up, double mass) {
    const auto g = ecef_to_geodetic(base_ecef);
    const Vec3 up{std::cos(g.lat) * std::cos(g.lon), std::cos(g.lat) * std::sin(g.lon), std::sin(g.lat)};
    const Vec3 east{-std::sin(g.lon), std::cos(g.lon), 0.0};
    const Vec3 r = geodetic_to_ecef({g.lat, g.lon, height}) + east * east_offset;
    const Vec3 v = east * v_east + up * v_up + cross(kOmega, r);
    return {r.x, r.y, r.z, v.x, v.y, v.z, mass, 0.0};
}

template <class F>
bool throws(F f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

void show(const rc::Result& r) { std::fprintf(stderr, "  outcome %s: %s\n", rc::to_string(r.outcome), r.reason.c_str()); }

double angle(const Vec3& a, const Vec3& b) { return std::acos(std::clamp(dot(a, b) / (norm(a) * norm(b)), -1.0, 1.0)); }

// --- Frames -----------------------------------------------------------------------------------

TEST(Phase19Frames, PadEnuIsOnTheEllipsoidAndRightHanded) {
    const rc::Site s;
    const rc::Frames f = rc::make_frames(s);
    const auto g = ecef_to_geodetic(f.pad);
    EXPECT_NEAR(g.lat, 28.5 * kDeg, 1e-12);
    EXPECT_NEAR(g.lon, 0.0, 1e-12);
    EXPECT_NEAR(g.h, 0.0, 1e-6);
    // Independent WGS 84 formula for the pad (lon 0).
    const double e2 = earth::kFlattening * (2.0 - earth::kFlattening);
    const double n = earth::kRadius / std::sqrt(1.0 - e2 * std::pow(std::sin(28.5 * kDeg), 2));
    EXPECT_NEAR(f.pad.x, n * std::cos(28.5 * kDeg), 1e-6);
    EXPECT_NEAR(f.pad.y, 0.0, 1e-9);
    EXPECT_NEAR(f.pad.z, n * (1.0 - e2) * std::sin(28.5 * kDeg), 1e-6);
    for (const Vec3* a : {&f.e, &f.n, &f.u, &f.te, &f.tn, &f.tu}) EXPECT_NEAR(norm(*a), 1.0, 1e-14);
    EXPECT_NEAR(dot(f.e, f.n), 0.0, 1e-14);
    EXPECT_NEAR(dot(f.e, f.u), 0.0, 1e-14);
    EXPECT_NEAR(norm(cross(f.e, f.n) - f.u), 0.0, 1e-14);   // east x north = up
    EXPECT_NEAR(norm(cross(f.te, f.tn) - f.tu), 0.0, 1e-14);
    EXPECT_GT(f.n.z, 0.0);  // north points to +z
}

TEST(Phase19Frames, TowerGateAndZoneWhereTheSiteSays) {
    const rc::Site s;
    const rc::Frames f = rc::make_frames(s);
    const Vec3 t = rc::pad_enu(f, f.tower);
    EXPECT_NEAR(t.x, 0.0, 1e-6);
    EXPECT_NEAR(t.y, 500.0, 1e-3);   // the ellipsoid point below (0, 500, 0) in pad ENU
    EXPECT_LT(std::abs(t.z), 0.05);  // curvature drop at 500 m: about 0.02 m
    EXPECT_NEAR(ecef_to_geodetic(f.tower).h, 0.0, 1e-6);
    EXPECT_NEAR(ecef_to_geodetic(f.gate).h, 200.0, 1e-6);
    EXPECT_NEAR(norm(f.gate - f.tower), 200.0, 1e-6);  // straight up the tower axis
    const Vec3 z = rc::pad_enu(f, f.zone);
    EXPECT_NEAR(z.x, 5000.0, 1e-2);  // the ellipsoid point below: 1.5 mm short, from the curvature
    EXPECT_NEAR(z.y, 0.0, 1e-2);
    EXPECT_NEAR(ecef_to_geodetic(f.zone).h, 0.0, 1e-6);
    // A configurable geometry moves with its inputs.
    rc::Site s2 = s;
    s2.tower_e = 300.0;
    s2.tower_n = -200.0;
    const Vec3 t2 = rc::pad_enu(rc::make_frames(s2), rc::make_frames(s2).tower);
    EXPECT_NEAR(t2.x, 300.0, 1e-3);
    EXPECT_NEAR(t2.y, -200.0, 1e-3);
}

TEST(Phase19Frames, EarthRotationRegression) {
    const Vec3 r{6.0e6, 1.0e6, 2.0e6};
    EXPECT_NEAR(norm(rc::eci_to_ecef(r, 0.0) - r), 0.0, 1e-9);  // ECEF = ECI at t = 0
    // A quarter turn: ECI +x is ECEF -y.
    const double quarter = (std::numbers::pi / 2.0) / earth::kRotationRate;
    const Vec3 q = rc::eci_to_ecef({1.0, 0.0, 0.0}, quarter);
    EXPECT_NEAR(q.x, 0.0, 1e-12);
    EXPECT_NEAR(q.y, -1.0, 1e-12);
    // One sidereal rotation returns the frame.
    const double day = 2.0 * std::numbers::pi / earth::kRotationRate;
    EXPECT_NEAR(norm(rc::eci_to_ecef(r, day) - r), 0.0, 1e-6);
    // A point at rest on the Earth: its ECI velocity is omega x r, its ground velocity zero, and
    // its ECEF position does not move.
    const Vec3 p = geodetic_to_ecef({28.5 * kDeg, 0.0, 0.0});
    for (const double t : {0.0, 100.0, 3600.0}) {
        const Vec3 r_eci{std::cos(earth::kRotationRate * t) * p.x - std::sin(earth::kRotationRate * t) * p.y,
                         std::sin(earth::kRotationRate * t) * p.x + std::cos(earth::kRotationRate * t) * p.y, p.z};
        const Vec3 v_eci = cross(kOmega, r_eci);
        const rc::Y y{r_eci.x, r_eci.y, r_eci.z, v_eci.x, v_eci.y, v_eci.z, 1.0, 0.0};
        EXPECT_NEAR(norm(rc::ground_velocity_ecef(y, t)), 0.0, 1e-9);
        EXPECT_NEAR(norm(rc::eci_to_ecef(r_eci, t) - p), 0.0, 1e-6);
    }
    // A ground velocity due east at the pad appears in ECEF along the pad's east axis.
    const rc::Frames f = rc::make_frames(rc::Site{});
    const Vec3 v_eci = f.e * 10.0 + cross(kOmega, f.pad);
    const rc::Y y{f.pad.x, f.pad.y, f.pad.z, v_eci.x, v_eci.y, v_eci.z, 1.0, 0.0};
    EXPECT_NEAR(norm(rc::ground_velocity_ecef(y, 0.0) - f.e * 10.0), 0.0, 1e-12);
}

// --- Thrust and the impact predictor --------------------------------------------------------------

TEST(Phase19Engines, ThrustComesFromTheLiftoffRatedThrust) {
    const rc::Booster b = booster(0.10);
    const double f0 = b.liftoff_rated_thrust;
    EXPECT_NEAR(b.mdot(0.30) * rc::kG0 * b.isp_sl, 0.30 * f0, 1e-6 * f0);
    EXPECT_NEAR(b.mdot(0.03) * rc::kG0 * b.isp_sl, 0.03 * f0, 1e-6 * f0);
    // S-08 finding (why P19-13 superseded it): 3 % of the liftoff-rated thrust is below the dry
    // booster's weight (T/W ~0.90); the approved 10 % gives ~3.0.
    const double tw = 0.03 * f0 / (b.dry * earth::kMu / (earth::kRadius * earth::kRadius));
    EXPECT_NEAR(tw, 0.9, 0.01);
    EXPECT_LT(tw, 1.0);
    EXPECT_NEAR(rc::Booster{}.landing_fraction, 0.10, 0.0);
    EXPECT_NEAR(10.0 / 3.0 * tw, 3.0, 0.04);
}

TEST(Phase19Predictor, ShortDropMatchesTheFallTime) {
    rc::Booster b = booster(0.10);
    b.cd = 0.0;  // vacuum-like drop: the analytical time with local gravity
    const rc::Site s;
    const rc::Frames f = rc::make_frames(s);
    const double h = 1000.0;
    const rc::Y y = state_above(f.pad, h, 0.0, 0.0, 0.0, 200000.0);
    const rc::Impact i = rc::predict_impact(b, s, {}, 0.0, y);
    ASSERT_TRUE(i.found);
    // Effective gravity at the pad (gravity minus centrifugal), WGS 84 normal gravity at 28.5 deg:
    // about 9.7914 m/s^2; the fall time sqrt(2h/g) to well under 0.1 %.
    const double g = 9.7914;
    EXPECT_NEAR(i.t, std::sqrt(2.0 * h / g), 1e-3 * std::sqrt(2.0 * h / g));
    EXPECT_LT(std::hypot(i.pad_e, i.pad_n), 1.0);  // Coriolis drift over 14 s from 1 km: ~0.2 m
    EXPECT_NEAR(i.tower_distance, 500.0, 1.0);
    EXPECT_NEAR(i.zone_distance, std::hypot(5000.0, 0.0), 1.0);
}

// --- Outcomes (synthetic, hypothetical states) ------------------------------------------------

struct DescentRun {
    rc::Result r;
    rc::Booster b;
};

DescentRun descent(double landing_fraction, double height = 6000.0, double offset = 300.0, rc::Site s = {}) {
    const rc::Booster b = booster(landing_fraction);
    const rc::Frames f = rc::make_frames(s);
    const rc::Y y = state_above(f.tower, height, offset, -20.0, -220.0, b.dry + 25000.0);
    return {rc::fly_return(b, s, {}, {}, {}, {}, 0.0, y, true, rc::Phase::Descent), b};
}

TEST(Phase19Outcomes, LandingBurnReachesTheApproachGateWithEveryMargin) {
    // The approved 10 % landing thrust (P19-13; T/W ~3 at the dry mass), hypothetical state.
    const DescentRun run = descent(0.10);
    const rc::Result& r = run.r;
    show(r);
    ASSERT_TRUE(r.outcome == rc::Outcome::GateReached);
    ASSERT_TRUE(r.gate.size() == 4u);
    for (const auto& g : r.gate) {
        EXPECT_TRUE(g.pass);
        EXPECT_GT(g.margin, 0.0);
        EXPECT_NEAR(g.margin, g.limit - std::abs(g.value), 1e-12);
    }
    EXPECT_TRUE(r.abort_phase == rc::Phase::Done);
    ASSERT_TRUE(r.burns.size() == 1u);
    EXPECT_TRUE(r.burns[0].name == "landing");
    EXPECT_NEAR(r.burns[0].propellant, r.propellant_start - r.propellant_left, 1e-6);
    EXPECT_GT(r.propellant_left, 0.0);
    EXPECT_GT(r.min_landing_tw, 1.0);
    EXPECT_FALSE(r.analysis_only);
    // The gate is the gate, not capture: the vertical error is about the 200 m gate point.
    EXPECT_TRUE(r.predicted.evaluated);
    EXPECT_TRUE(r.predicted.outcome == rc::Outcome::GateReached);
}

TEST(Phase19Outcomes, ThreePercentLandingThrustCannotHoverAndIsReported) {
    const DescentRun run = descent(0.03);
    const rc::Result& r = run.r;
    EXPECT_TRUE(r.outcome != rc::Outcome::GateReached);
    EXPECT_TRUE(r.abort_phase != rc::Phase::Done);  // the phase gate aborted (P19-01)
    EXPECT_TRUE(r.predicted.outcome == rc::Outcome::GateMissed);
    EXPECT_TRUE(r.predicted.reason.find("thrust / weight") != std::string::npos);
    EXPECT_GT(r.predicted.min_landing_tw, 0.0);
    EXPECT_LT(r.predicted.min_landing_tw, 1.0);
    // This start is 300 m from the tower axis, inside the 2 km keep-out: the abort cannot pass.
    EXPECT_TRUE(r.outcome == rc::Outcome::AbortFailed);
    EXPECT_LT(r.impact.min_tower_distance, 2000.0);
}

TEST(Phase19Outcomes, AbortEndsInTheZoneOnlyWhenEveryRuleHolds) {
    // Above the zone centre, 5 km up, with the former 3 % landing thrust (so the landing is
    // infeasible, hypothetical): the abort predicts an
    // impact in the zone; actual impact in the zone; keep-out never entered.
    const rc::Booster b = booster(0.03);
    rc::Site s;
    const rc::Frames f = rc::make_frames(s);
    const rc::Y y = state_above(f.zone, 5000.0, 100.0, 0.0, -150.0, b.dry + 5000.0);
    const rc::Result r = rc::fly_return(b, s, {}, {}, {}, {}, 0.0, y, false, rc::Phase::Descent);
    show(r);
    ASSERT_TRUE(r.outcome == rc::Outcome::AbortInZone);
    EXPECT_LE(r.impact.zone_distance, s.zone_radius);
    EXPECT_GE(r.impact.min_tower_distance, s.keepout_radius);
    EXPECT_TRUE(r.burns.empty());  // predicted 0.1 km from the centre: inside the 0.5 R margin, no burn
    // A 50 m zone: the abort burn moves the impact toward the centre (P19-06) and succeeds ...
    s.zone_radius = 50.0;
    const rc::Result r2 = rc::fly_return(b, s, {}, {}, {}, {}, 0.0, y, false, rc::Phase::Descent);
    show(r2);
    EXPECT_TRUE(r2.outcome == rc::Outcome::AbortInZone);
    ASSERT_TRUE(r2.burns.size() == 1u);
    EXPECT_TRUE(r2.burns[0].name == "abort");
    EXPECT_LE(r2.impact.zone_distance, 50.0);
    // ... but with no propellant left it cannot, and the failure says where it fell.
    rc::Y empty = y;
    empty[6] = b.dry;
    const rc::Result r3 = rc::fly_return(b, s, {}, {}, {}, {}, 0.0, empty, false, rc::Phase::Descent);
    show(r3);
    EXPECT_TRUE(r3.outcome == rc::Outcome::AbortFailed);
    EXPECT_GT(r3.impact.zone_distance, 50.0);
    EXPECT_TRUE(r3.reason.find("zone centre") != std::string::npos);
}

TEST(Phase19Outcomes, TurnRateLimitHoldsOnEverySegment) {
    for (const double fraction : {0.10, 0.03}) {
        const DescentRun run = descent(fraction);
        const auto& cmds = run.r.commands;
        ASSERT_GT(cmds.size(), 10u);
        for (std::size_t i = 1; i < cmds.size(); ++i) {
            EXPECT_NEAR(cmds[i].t, cmds[i - 1].t_end, 1e-12);  // contiguous segments
            const double dt = cmds[i].t - cmds[i - 1].t;
            // Directions are inertial and change only at the guidance steps (dt <= 0.1 s).
            EXPECT_LE(angle(cmds[i].u, cmds[i - 1].u), 10.0 * kDeg * std::max(dt, 0.1) + 1e-9);
        }
    }
}

TEST(Phase19Outcomes, InvalidInputsAreRefused) {
    const rc::Site s;
    const rc::Y y{};
    rc::Booster b = booster(0.10);
    b.landing_fraction = 0.0;
    EXPECT_TRUE(throws([&] { (void)rc::fly_return(b, s, {}, {}, {}, {}, 0.0, y); }));
    b = booster(0.10);
    b.throttle_min = 0.9;
    b.throttle_max = 0.5;
    EXPECT_TRUE(throws([&] { (void)rc::fly_return(b, s, {}, {}, {}, {}, 0.0, y); }));
    rc::Site bad = s;
    bad.gate_height = bad.catch_height;
    EXPECT_TRUE(throws([&] { (void)rc::fly_return(booster(0.10), bad, {}, {}, {}, {}, 0.0, y); }));
    EXPECT_TRUE(throws([&] { (void)rc::fly_return(booster(0.10), s, {}, {}, {}, {}, 0.0, y, false, rc::Phase::LandingBurn); }));
}

// --- No undocumented defaults ------------------------------------------------------------------

std::map<std::string, double> read_config() {
    std::ifstream in(std::string(VTVL_SOURCE_DIR) + "/config/recovery/expansion_recovery.toml");
    if (!in) throw std::runtime_error("cannot read the recovery config");
    std::map<std::string, double> out;
    std::string line;
    std::string table;
    while (std::getline(in, line)) {
        if (const auto h = line.find('#'); h != std::string::npos) line = line.substr(0, h);
        const auto first = line.find_first_not_of(" \t");
        if (first == std::string::npos) continue;
        line = line.substr(first);
        if (line[0] == '[') {
            table = line.substr(1, line.find(']') - 1);
            continue;
        }
        const auto eq = line.find('=');
        std::string key = line.substr(0, eq);
        key = key.substr(0, key.find_last_not_of(" \t") + 1);
        out[table + "." + key] = std::stod(line.substr(eq + 1));
    }
    return out;
}

// E4-A1-G1: the event-location tolerance the output reports is the one the locator uses; the
// documented value (MATHEMATICAL_MODEL 38) is 1e-9 s.
TEST(Phase19Config, EventLocationToleranceIsTheDocumentedValue) {
    EXPECT_TRUE(rc::kEventLocationTolerance == 1e-9);
}

TEST(Phase19Config, LibraryDefaultsEqualTheScenarioFile) {
    const auto c = read_config();
    const rc::Booster b;
    const rc::Site s;
    const rc::GateTolerance t;
    const rc::Limits l;
    const rc::Guidance g;
    const rc::Options o;
    const std::map<std::string, double> lib{
        {"engines.boostback_fraction", b.boostback_fraction}, {"engines.landing_fraction", b.landing_fraction},
        {"engines.entry_fraction", b.entry_fraction}, {"engines.throttle_min", b.throttle_min},
        {"engines.throttle_max", b.throttle_max}, {"engines.max_accel_g", b.max_accel_g},
        {"engines.turn_rate_deg_s", b.turn_rate_deg}, {"aero.cd", b.cd}, {"aero.diameter_m", b.diameter},
        {"aero.nose_radius_m", b.nose_radius}, {"site.pad_latitude_deg", s.pad_latitude_deg}, {"site.tower_e_m", s.tower_e},
        {"site.tower_n_m", s.tower_n}, {"site.catch_height_m", s.catch_height}, {"site.gate_height_m", s.gate_height},
        {"site.zone_e_m", s.zone_e}, {"site.zone_n_m", s.zone_n}, {"site.zone_radius_m", s.zone_radius},
        {"site.keepout_radius_m", s.keepout_radius}, {"gate.horizontal_position_m", t.horizontal_position},
        {"gate.vertical_position_m", t.vertical_position}, {"gate.horizontal_speed_mps", t.horizontal_speed},
        {"gate.vertical_speed_mps", t.vertical_speed}, {"limits.q_limit_pa", l.q_limit},
        {"limits.heat_limit_w_m2", l.heat_limit}, {"limits.entry_interface_m", l.entry_interface},
        {"guidance.flip_tolerance_deg", g.flip_tolerance_deg}, {"guidance.boostback_tolerance_m", g.boostback_tolerance},
        {"guidance.landing_plan_throttle", g.landing_plan_throttle}, {"guidance.ignition_grid_s", g.ignition_grid},
        {"guidance.abort_margin", g.abort_margin}, {"guidance.dt_s", g.dt},
        {"guidance.boostback_vertical", g.boostback_vertical ? 1.0 : 0.0},
        {"entry_steering.tilt_max_deg", g.entry_tilt_max_deg}, {"entry_steering.miss_tolerance_m", g.entry_miss_tolerance},
        {"entry_steering.reserve_update_s", g.reserve_update}, {"environment.density_scale", o.env.density_scale},
        {"environment.wind_east_mps", o.env.wind_east}, {"environment.wind_north_mps", o.env.wind_north},
        {"environment.wind_ceiling_m", o.env.wind_ceiling}, {"downrange.uprange_m", 0.0}, {"downrange.burned_site", 0.0}, {"numerics.rtol", o.rtol},
        {"numerics.atol", o.atol}, {"numerics.max_steps_per_second", o.max_steps_per_second}};
    EXPECT_TRUE(c.size() == lib.size());
    for (const auto& [k, v] : lib) {
        ASSERT_TRUE(c.count(k));
        EXPECT_TRUE(c.at(k) == v);
    }
}

}  // namespace
