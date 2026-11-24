// Phase 18: ascent of the sized vehicle to orbit (decisions E3, S-06, S-07, P17-01, P18).
// Drag is a LABELLED PLACEHOLDER (S-07). The vehicle masses are read from the generated file
// config/vehicles/expansion_sized.toml (P17-04), so these tests follow the sizing tool.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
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
    EXPECT_NEAR(f.t_ignition - f.t_burnout, m.staging_coast, 1e-12);
    // Burnout: the booster has its dry mass and its return reserve left.
    EXPECT_NEAR(f.y_burnout[6], v.booster.dry + v.booster.reserve + v.ship_stack(), 1e-4);
    EXPECT_TRUE(f.y_ignition[6] == v.ship_stack());  // the booster separated; nothing burned in the coast
    // The logged samples at the end of the vertical rise and of the pitch-over.
    bool seen_vertical = false;
    for (const auto& s : f.log) {
        if (s.phase == as::Phase::Vertical && s.t == f.t_vertical) {
            EXPECT_NEAR(s.air_speed, m.vertical_speed, 1e-6);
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

TEST(Phase18Ascent, MoreSpacecraftThrustSolvesAndLeavesMore) {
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
    as::Vehicle v = sized();
    v.max_accel_g = 2.0;
    const auto g = as::fly(v, {}, s, {});
    EXPECT_TRUE(!g.ok);
    EXPECT_TRUE(g.error.find("ran out of propellant") != std::string::npos);
}
