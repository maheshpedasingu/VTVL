// Phase 18 (revised 18b): ascent of the sized vehicle to orbit (decisions E3, S-06, S-07, P17-01,
// P18-01 to P18-11). Minimum throttle, separation and ignition values are UNRESOLVED placeholders.
// Drag is a LABELLED PLACEHOLDER (S-07). The vehicle masses are read from the generated file
// config/vehicles/expansion_sized.toml (P17-04), so these tests follow the sizing tool.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>

#include "orbit/ascent.hpp"
#include "orbit/constants.hpp"

namespace {

using namespace vtvl::orbit;
namespace as = vtvl::orbit::ascent;

// The plain "key = number" lines of the [assumptions], [booster] and [spacecraft] tables (the
// project's TOML subset reader does not take the file's [[...]] tables, which are not needed here).
std::map<std::string, double> read_sized() {
    std::ifstream in(std::string(VTVL_SOURCE_DIR) + "/config/vehicles/expansion_sized.toml");
    if (!in) throw std::runtime_error("cannot read config/vehicles/expansion_sized.toml");
    std::map<std::string, double> out;
    std::string line, section;
    while (std::getline(in, line)) {
        if (line.rfind("[", 0) == 0) {
            section = line;
            continue;
        }
        const auto eq = line.find(" = ");
        if (eq == std::string::npos || line[0] == '#') continue;
        if (section != "[assumptions]" && section != "[booster]" && section != "[spacecraft]") continue;
        const std::string value = line.substr(eq + 3);
        if (value.empty() || value[0] == '"') continue;
        out[section + line.substr(0, eq)] = std::stod(value);
    }
    return out;
}

as::Vehicle sized() {
    static const auto d = read_sized();
    as::Vehicle v;
    v.payload = d.at("[assumptions]payload");
    v.booster = {d.at("[booster]dry_kg"), d.at("[booster]propellant_kg"), d.at("[booster]reserve_kg"),
                 d.at("[assumptions]booster_isp_sl"), d.at("[assumptions]booster_isp_vac")};
    v.ship = {d.at("[spacecraft]dry_kg"), d.at("[spacecraft]propellant_kg"), d.at("[spacecraft]reserve_kg"),
              d.at("[assumptions]ship_isp_sl"), d.at("[assumptions]ship_isp_vac")};
    return v;
}

bool ok_or_print(bool ok, const std::string& error) {
    if (!ok) std::fprintf(stderr, "  error: %s\n", error.c_str());
    return ok;
}

template <class F>
bool throws_invalid(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

// A steering close to the solved one (measured), for tests that do not need the solution.
const as::Steering kNear{3.16, 0.5385, -1.989e-3, -0.01236, 308.02};

}  // namespace

TEST(Phase18Ascent, IspFallsLinearlyWithAmbientPressure) {
    EXPECT_TRUE(as::isp_at_pressure(311.0, 340.0, 0.0) == 340.0);
    EXPECT_NEAR(as::isp_at_pressure(311.0, 340.0, 101325.0), 311.0, 1e-12);
    EXPECT_NEAR(as::isp_at_pressure(311.0, 340.0, 101325.0 / 2.0), 325.5, 1e-12);
}

TEST(Phase18Ascent, CdTableInterpolatesAndClamps) {
    as::Vehicle v = sized();
    EXPECT_TRUE(v.cd(0.0) == 0.5);
    EXPECT_TRUE(v.cd(5.0) == 0.5);  // default: constant placeholder
    v.cd_mach = {{0.0, 0.3}, {1.0, 0.7}, {3.0, 0.4}};
    EXPECT_NEAR(v.cd(0.5), 0.5, 1e-15);
    EXPECT_NEAR(v.cd(2.0), 0.55, 1e-15);
    EXPECT_TRUE(v.cd(-1.0) == 0.3);
    EXPECT_TRUE(v.cd(9.0) == 0.4);
    v.validate();
    v.cd_mach = {{1.0, 0.5}, {0.5, 0.5}};
    EXPECT_TRUE(throws_invalid([&] { v.validate(); }));
}

TEST(Phase18Ascent, BadVehiclesAreRefused) {
    as::Vehicle v = sized();
    v.booster_tw = 0.9;  // cannot lift off
    EXPECT_TRUE(throws_invalid([&] { v.validate(); }));
    v = sized();
    v.ship.reserve = v.ship.propellant;
    EXPECT_TRUE(throws_invalid([&] { v.validate(); }));
    v = sized();
    v.booster.isp_sl = 400.0;  // above vacuum
    EXPECT_TRUE(throws_invalid([&] { v.validate(); }));
}

TEST(Phase18Ascent, PhasesEndExactlyOnTheirEvents) {
    const as::Vehicle v = sized();
    const as::Mission m;
    const auto f = as::fly(v, m, kNear, {}, true);
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    EXPECT_LT(0.0, f.t_vertical);
    EXPECT_LT(f.t_vertical, f.t_pitchover);
    EXPECT_LT(f.t_pitchover, f.t_burnout);
    // Nominal: separation at MECO, ignition at the planned time (its conditions already hold).
    EXPECT_TRUE(f.t_separation == f.t_burnout);
    EXPECT_NEAR(f.t_ignition - f.t_burnout, m.staging_coast, 1e-12);
    EXPECT_TRUE(f.t_ignition == f.t_planned_ignition);
    // MECO: the booster has its dry mass and its return reserve left.
    EXPECT_NEAR(f.y_burnout[6], v.booster.dry + v.booster.reserve + v.ship_stack(), 1e-4);
    EXPECT_TRUE(f.y_ignition[6] == v.ship_stack());  // the booster separated; nothing burned in the coast
    EXPECT_TRUE(f.y_booster_ignition[6] == v.booster_empty());
    // The logged samples at the end of the vertical rise and of the pitch-over.
    bool seen_vertical = false;
    for (const auto& s : f.log) {
        if (s.phase == as::Phase::Vertical && s.t == f.t_vertical) {
            EXPECT_NEAR(s.air_speed, m.pitchover_speed, 1e-6);
            seen_vertical = true;
        }
    }
    EXPECT_TRUE(seen_vertical);
    EXPECT_NEAR(f.t_cutoff - f.t_ignition, kNear.t_cut, 1e-9);
}

TEST(Phase18Ascent, LossesAddUpToTheSpeedGained) {
    // int F/m dt - (gravity + drag + steering) = |v_cutoff| - |v_pad| (an identity of the
    // integrals; checks the loss bookkeeping and the integration).
    const as::Vehicle v = sized();
    const as::Mission m;
    const auto f = as::fly(v, m, kNear, {});
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    const auto y0 = as::pad_state(v, m);
    const double v0 = std::hypot(y0[3], y0[4], y0[5]);
    const double v1 = std::hypot(f.y_cutoff[3], f.y_cutoff[4], f.y_cutoff[5]);
    EXPECT_NEAR(f.ideal_dv() - f.gravity_loss() - f.drag_loss() - f.steering_loss(), v1 - v0, 1e-4);
    EXPECT_NEAR(v0, earth::kRotationRate * std::hypot(y0[0], y0[1]), 1e-9);
    EXPECT_GT(f.gravity_loss(), 0.0);
    EXPECT_GT(f.drag_loss(), 0.0);
    EXPECT_GT(f.steering_loss(), 0.0);
}

TEST(Phase18Ascent, SpacecraftBurnFollowsTheRocketEquationInVacuumIsp) {
    // With the spacecraft's sea-level Isp set to its vacuum Isp, its burn has a constant Isp, and
    // the speed it adds (ideal dv) must be Isp g0 ln(m_ignition / m_cutoff).
    as::Vehicle v = sized();
    v.ship.isp_sl = v.ship.isp_vac;
    const auto f = as::fly(v, {}, kNear, {});
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    const double dv = f.y_cutoff[7] - f.y_ignition[7];
    EXPECT_NEAR(dv, v.ship.isp_vac * as::kG0 * std::log(f.y_ignition[6] / f.y_cutoff[6]), 1e-5);
}

TEST(Phase18Ascent, ThrottleHoldsTheAccelerationLimit) {
    const as::Vehicle v = sized();
    const auto f = as::fly(v, {}, kNear, {}, true);
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    EXPECT_NEAR(f.max_accel_g, v.max_accel_g, 1e-9);  // the limit is reached (late in the booster burn)
    bool throttled = false;
    for (const auto& s : f.log) {
        EXPECT_LE(s.accel_g, v.max_accel_g + 1e-9);
        if (s.throttle < 0.999) throttled = true;
    }
    EXPECT_TRUE(throttled);
    // Without the limit the booster's thrust acceleration goes above 4 g.
    as::Vehicle free = v;
    free.max_accel_g = 100.0;
    EXPECT_GT(as::fly(free, {}, kNear, {}).max_accel_g, 4.5);
}

TEST(Phase18Ascent, BoosterIspFollowsTheAtmosphere) {
    const auto f = as::fly(sized(), {}, kNear, {}, true);
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    ASSERT_TRUE(!f.log.empty());
    EXPECT_NEAR(f.log.front().isp, 311.0, 1e-9);  // on the pad: sea level
    double isp_at_burnout = 0.0;
    for (const auto& s : f.log) {
        if (s.phase == as::Phase::GravityTurn) isp_at_burnout = s.isp;
    }
    EXPECT_GT(isp_at_burnout, 339.9);  // near vacuum at staging
    EXPECT_LE(isp_at_burnout, 340.0);
}

TEST(Phase18Ascent, SizedVehicleReachesTheTargetOrbitWithPropellantToSpare) {
    // Exit gate AV-1/AV-2: the solved ascent reaches the 200 km, 28.5 deg circular orbit and the
    // spacecraft keeps more than its landing reserve.
    const as::Vehicle v = sized();
    const as::Mission m;
    const auto s = as::solve(v, m, {});
    ASSERT_TRUE(ok_or_print(s.ok, s.error));
    EXPECT_LT(std::abs(s.errors[0]), 1e-4);   // km
    EXPECT_LT(std::abs(s.errors[1]), 1e-6);   // deg
    EXPECT_LT(std::abs(s.errors[2]), 1e-4);   // m/s
    EXPECT_LT(std::abs(s.errors[3]), 1e-6);   // deg
    EXPECT_GT(s.margin, 0.0);                 // measured 9.26 t
    // The kick is a maximum of the margin: half a degree either side leaves less.
    for (const double dk : {-0.5, 0.5}) {
        as::Steering g = s.steering;
        g.kick_deg += dk;
        const auto n = as::solve_for_kick(v, m, {}, g);
        ASSERT_TRUE(ok_or_print(n.ok, n.error));
        EXPECT_LT(n.margin, s.margin);
    }
    // AV-3 (reported, not a limit): the flown losses against the sizing's 1600 m/s (S-04).
    const auto& f = s.flight;
    const double losses = f.gravity_loss() + f.drag_loss() + f.steering_loss();
    EXPECT_GT(losses, 1000.0);
    EXPECT_LT(losses, 2000.0);
}

// Full validation (T-01): a campaign or sweep; runs with ctest -L full (CI runs it).
TEST(Phase18Ascent, Full_MoreSpacecraftThrustSolvesAndLeavesMore) {
    // Regression: with thrust-to-weight 1.0 the longest possible burn is shorter than the old
    // fixed first guess (300 s), and every kick failed. The first guess now follows the vehicle.
    as::Vehicle lo = sized();
    lo.ship_tw = 0.8;
    as::Vehicle hi = sized();
    hi.ship_tw = 1.0;
    const auto a = as::solve(lo, {}, {});
    const auto b = as::solve(hi, {}, {});
    ASSERT_TRUE(ok_or_print(a.ok, a.error));
    ASSERT_TRUE(ok_or_print(b.ok, b.error));
    EXPECT_GT(b.margin, a.margin);  // less gravity loss (measured 10.0 t against 7.5 t)
}

TEST(Phase18Ascent, ThrottleRangeIsHonouredAndShortfallsAreReported) {
    // P18-04: the throttle never leaves [throttle_min, throttle_max]. With a minimum of 0.9 the
    // booster cannot throttle down to 0.79 at MECO, so the 4 g limit is exceeded: the flight
    // completes, and says so.
    as::Vehicle v = sized();
    v.throttle_min = 0.9;
    const auto f = as::fly(v, {}, kNear, {}, true);
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    EXPECT_GE(f.min_throttle, 0.9 - 1e-12);
    EXPECT_GT(f.max_accel_g, 4.2);
    ASSERT_TRUE(f.violations.size() == 1);
    EXPECT_TRUE(f.violations[0].find("thrust acceleration") != std::string::npos);
    // The nominal 0.40 minimum does not bind: the booster's lowest throttle is about 0.79.
    const auto n = as::fly(sized(), {}, kNear, {});
    EXPECT_TRUE(n.violations.empty());
    EXPECT_NEAR(n.min_throttle, 0.789, 0.005);
    // A maximum below 1 lowers the liftoff thrust.
    v = sized();
    v.throttle_max = 0.9;
    const auto lo = as::fly(v, {}, kNear, {}, true);
    ASSERT_TRUE(!lo.log.empty());
    EXPECT_NEAR(lo.log.front().accel_g, 1.4 * 0.9, 1e-12);
    v.throttle_max = 0.7;  // 1.4 x 0.7 < 1: cannot lift off
    EXPECT_TRUE(throws_invalid([&] { v.validate(); }));
}

TEST(Phase18Ascent, SeparationConservesMomentumAndPartsTheStages) {
    const as::Vehicle v = sized();
    const as::Mission m;
    const auto f = as::fly(v, m, kNear, {});
    ASSERT_TRUE(ok_or_print(f.ok, f.error));
    const double ms = v.ship_stack();
    const double mb = v.booster_empty();
    for (int i = 3; i < 6; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const double dvs = f.y_separation[k] - f.y_burnout[k];
        const double dvb = f.y_booster_separation[k] - f.y_burnout[k];
        EXPECT_NEAR(ms * dvs + mb * dvb, 0.0, 1e-6);  // momentum
    }
    const double rel = std::hypot(f.y_separation[3] - f.y_booster_separation[3], f.y_separation[4] - f.y_booster_separation[4],
                                  f.y_separation[5] - f.y_booster_separation[5]);
    EXPECT_NEAR(rel, m.separation_dv, 1e-9);
    EXPECT_GE(f.clearance_at_ignition, m.min_clearance);
    EXPECT_NEAR(f.clearance_at_ignition, 3.07, 0.01);  // measured: 1 m/s for 3 s, plus drag
    EXPECT_LE(f.q_at_ignition, m.ignition_max_q);
}

TEST(Phase18Ascent, IgnitionWaitsForItsConditionsAndIsNeverForced) {
    const as::Vehicle v = sized();
    as::Mission m;
    m.min_clearance = 5.0;  // more than the 3.07 m reached by the planned time
    const auto a = as::fly(v, m, kNear, {}, true);
    ASSERT_TRUE(ok_or_print(a.ok, a.error));
    EXPECT_GT(a.t_ignition, a.t_planned_ignition + 1.0);
    EXPECT_NEAR(a.clearance_at_ignition, 5.0, 1e-6);  // located on the event
    bool waited = false;
    for (const auto& s : a.log) waited = waited || s.phase == as::Phase::IgnitionWait;
    EXPECT_TRUE(waited);
    m = {};
    m.ignition_max_q = 100.0;  // q is 136 Pa at the planned time
    const auto b = as::fly(v, m, kNear, {});
    ASSERT_TRUE(ok_or_print(b.ok, b.error));
    EXPECT_NEAR(b.q_at_ignition, 100.0, 1e-6);
    m = {};
    m.min_clearance = 1000.0;  // cannot be reached in 10 s at 1 m/s
    const auto c = as::fly(v, m, kNear, {});
    EXPECT_TRUE(!c.ok);
    EXPECT_TRUE(c.error.find("ignition conditions not met") != std::string::npos);
}

TEST(Phase18Ascent, EveryCandidateIsReportedAndOnlyFeasibleOnesWin) {
    // P18-03: kicks of 4 deg and more stage so low that the dynamic pressure is still above
    // 1 kPa 10 s after the planned ignition: infeasible, with the reason, never chosen.
    const as::Vehicle v = sized();
    as::Options o;
    o.kick_min = 3.0;
    o.kick_max = 5.0;
    o.kick_step = 0.5;
    const auto s = as::solve(v, {}, o);
    ASSERT_TRUE(ok_or_print(s.ok, s.error));
    int infeasible = 0;
    for (const auto& c : s.candidates) {
        if (!c.feasible) {
            ++infeasible;
            EXPECT_TRUE(!c.reason.empty());
            if (c.kick_deg >= 4.0 - 1e-9) EXPECT_TRUE(c.reason.find("ignition conditions") != std::string::npos);
        }
    }
    EXPECT_GE(infeasible, 3);
    EXPECT_LT(s.steering.kick_deg, 4.0);
    EXPECT_GT(s.margin, 0.0);
    // A 20 kPa dynamic-pressure limit (no throttle bucket) rules out every candidate: no answer is
    // invented.
    as::Vehicle q = v;
    q.q_limit = 20e3;
    o.kick_min = 2.0;
    o.kick_max = 3.5;
    const auto n = as::solve(q, {}, o);
    EXPECT_TRUE(!n.ok);
    EXPECT_TRUE(!n.candidates.empty());
    for (const auto& c : n.candidates) {
        EXPECT_TRUE(!c.feasible);
        if (c.converged) EXPECT_TRUE(c.reason.find("dynamic pressure") != std::string::npos);
    }
}

TEST(Phase18Ascent, ExitGatesAreMeasuredNotAssumed) {
    // P18-06 (revised, approved 2026-11-25): the gates pass for the nominal solution and fail on
    // their stated conditions; the sizing allowance is a reported finding, not a gate.
    const as::Vehicle v = sized();
    const as::Mission m;
    as::Steering g = as::first_guess(v);
    g.kick_deg = 3.162;
    const auto s = as::solve_for_kick(v, m, {}, g);
    ASSERT_TRUE(ok_or_print(s.ok, s.error));
    const auto ok = as::evaluate_gates(v, m, s, 1600.0);
    for (const auto& gate : ok.gates) EXPECT_TRUE(ok_or_print(gate.pass, gate.id + ": " + gate.detail));
    EXPECT_TRUE(ok.allowance == "WITHIN");
    EXPECT_NEAR(ok.allowance_ratio, 1488.4 / 1600.0, 1e-4);
    ASSERT_TRUE(ok.constraints.size() == 8);
    for (const auto& c : ok.constraints) EXPECT_TRUE(ok_or_print(c.pass, c.id + " " + c.name + ": " + c.detail));
    EXPECT_TRUE(!ok.constraints[1].applicable);  // C2: no q limit set (S-06)
    // Osculating perigee and apogee are reported, near 200 km (J2 makes the orbit slightly eccentric).
    EXPECT_NEAR(ok.perigee_altitude, 200e3, 1.0);
    EXPECT_NEAR(ok.apogee_altitude, 200e3, 1.0);
    // AV-3 does not fail when the allowance is exceeded: that is a finding, reported as EXCEEDS.
    const auto tight = as::evaluate_gates(v, m, s, 1400.0);
    EXPECT_TRUE(tight.gates[2].pass);
    EXPECT_TRUE(tight.allowance == "EXCEEDS");
    EXPECT_GT(tight.allowance_ratio, 1.0);
    EXPECT_TRUE(as::evaluate_gates(v, m, s, std::nan("")).allowance == "NOT_GIVEN");
    // AV-2 fails when a constraint is violated (minimum throttle 0.9 cannot hold 4 g): C1 fails.
    as::Vehicle t = v;
    t.throttle_min = 0.9;
    const auto st = as::solve_for_kick(t, m, {}, g);
    ASSERT_TRUE(ok_or_print(st.ok, st.error));
    const auto bad = as::evaluate_gates(t, m, st, 1600.0);
    EXPECT_TRUE(bad.gates[0].pass);
    EXPECT_TRUE(!bad.gates[1].pass);
    EXPECT_TRUE(!bad.constraints[0].pass);
    EXPECT_GT(bad.constraints[0].measured, 4.2);
    EXPECT_TRUE(bad.gates[1].detail.find("FAILS: C1") != std::string::npos);
    // AV-1 fails for a flight that is not solved for the target (and so AV-2 and AV-3 cannot pass).
    as::Solution unsolved = s;
    unsolved.errors[0] = 1.0;  // 1 km off
    const auto off = as::evaluate_gates(v, m, unsolved, 1600.0);
    EXPECT_TRUE(!off.gates[0].pass && !off.gates[1].pass && !off.gates[2].pass);
    // AV-3 fails if the loss accounting does not close.
    as::Solution broken = s;
    broken.flight.y_cutoff[8] += 1.0;  // 1 m/s booked to gravity loss that did not happen
    EXPECT_TRUE(!as::evaluate_gates(v, m, broken, 1600.0).gates[2].pass);
}

// Full validation (T-01): a campaign or sweep; runs with ctest -L full (CI runs it).
TEST(Phase18Ascent, Full_PitchOverTriggerAndStagingCoastSensitivity) {
    // P18-02: the preliminary 50 m/s trigger and 3 s coast, varied; every case is re-solved.
    const as::Vehicle v = sized();
    for (const double trigger : {30.0, 50.0, 80.0}) {
        as::Mission m;
        m.pitchover_speed = trigger;
        const auto s = as::solve(v, m, {});
        ASSERT_TRUE(ok_or_print(s.ok, s.error));
        EXPECT_GT(s.margin, 0.0);
    }
    double previous = std::numeric_limits<double>::infinity();
    for (const double coast : {1.0, 3.0, 6.0}) {
        as::Mission m;
        m.staging_coast = coast;
        const auto s = as::solve(v, m, {});
        ASSERT_TRUE(ok_or_print(s.ok, s.error));
        EXPECT_LT(s.margin, previous);  // a longer unpowered coast loses more to gravity
        previous = s.margin;
    }
}

// Full validation (T-01): a campaign or sweep; runs with ctest -L full (CI runs it).
TEST(Phase18Ascent, Full_MinimumThrottleSweep) {
    // P18-04: feasible while the minimum throttle is below the booster's lowest need (0.79).
    for (const double tmin : {0.4, 0.5, 0.6, 0.7, 0.8, 0.9}) {
        as::Vehicle v = sized();
        v.throttle_min = tmin;
        const auto s = as::solve(v, {}, {});
        EXPECT_TRUE(s.ok == (tmin < 0.789));
    }
}

TEST(Phase18Ascent, FlightIsDeterministic) {
    const auto a = as::fly(sized(), {}, kNear, {});
    const auto b = as::fly(sized(), {}, kNear, {});
    ASSERT_TRUE(a.ok && b.ok);
    for (std::size_t i = 0; i < a.y_cutoff.size(); ++i) EXPECT_TRUE(a.y_cutoff[i] == b.y_cutoff[i]);
}

TEST(Phase18Ascent, TooLittlePropellantIsReportedNotHidden) {
    // A cutoff later than the longest possible burn is refused before flying ...
    as::Steering s = kNear;
    s.t_cut = 400.0;
    const auto f = as::fly(sized(), {}, s, {});
    EXPECT_TRUE(!f.ok);
    EXPECT_TRUE(f.error.find("cutoff time") != std::string::npos);
    // ... and a burn that is possible in principle (a 2 g limit would slow the flow near empty)
    // but runs dry at full flow is stopped when the propellant is gone, with a message.
    // (Constant pitch, so it climbs: the descending steering above would reach the ground first.)
    as::Vehicle v = sized();
    v.max_accel_g = 2.0;
    as::Steering climb = s;
    climb.b = 0.0;
    const auto g = as::fly(v, {}, climb, {});
    EXPECT_TRUE(!g.ok);
    EXPECT_TRUE(ok_or_print(g.error.find("ran out of propellant") != std::string::npos, g.error));
    // A trajectory that reaches the ground fails with that reason (it is never flown on below it).
    const auto ground = as::fly(v, {}, s, {});
    EXPECT_TRUE(!ground.ok);
    EXPECT_TRUE(ok_or_print(ground.error.find("reached the ground") != std::string::npos, ground.error));
    EXPECT_TRUE(ground.termination == as::Termination::GroundImpact);
}
