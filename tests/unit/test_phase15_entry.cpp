// Phase 15: atmospheric entry and the entry corridor (decisions H2, H7, P15-01 to P15-03;
// ENT-01, ENT-V1). Spacecraft values are LABELLED PLACEHOLDERS (P15-02).
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "orbit/constants.hpp"
#include "orbit/entry.hpp"
#include "orbit/freereturn.hpp"
#include "orbit/time.hpp"

namespace {

using namespace vtvl::orbit;
namespace en = vtvl::orbit::entry;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kE = 2.718281828459045;

State equatorial(double speed) { return {{earth::kRadius + 120e3, 0.0, 0.0}, {0.0, speed, 0.0}}; }

}  // namespace

TEST(Phase15Entry, AllenEggersBallisticPeaksForASteepEntry) {
    // Ballistic entry (L/D = 0) into rho0 exp(-z/H), no gravity effect to speak of at 30 deg and
    // 11 km/s: Allen and Eggers (NACA Report 1381, 1958) give the peak deceleration
    //   a* = V^2 sin|gamma| / (2 e H) at V = V_E e^(-1/2), and the peak heat flux of
    //   q = k sqrt(rho / R_N) V^3 at rho = beta sin|gamma| / (3 H), V = V_E e^(-1/6).
    en::Options o;
    o.test_rho0 = 1.225;
    o.test_scale_height = 7'200.0;
    o.rotating_atmosphere = false;
    o.j2 = false;
    o.sample = 0.05;
    o.capture_altitude = 5e3;
    en::Vehicle v;
    v.lift_to_drag = 0.0;
    const double ve = 11'000.0, gam = 30.0 * kDeg, H = o.test_scale_height;
    const auto r = en::fly(en::with_flight_path_angle(equatorial(ve), -gam), 0.0, v, o);
    ASSERT_TRUE(r.outcome == en::Outcome::Captured);
    // The state at 120 km has a speed and angle slightly changed by gravity on the way down to
    // the peak; 2 % covers it (measured below 1 %).
    const double a_star = ve * ve * std::sin(gam) / (2.0 * kE * H) / en::kG0;
    EXPECT_NEAR(r.peak_g, a_star, 0.02 * a_star);
    const double rho_q = v.ballistic_coefficient * std::sin(gam) / (3.0 * H);
    const double q_star = en::kSuttonGraves * std::sqrt(rho_q / v.nose_radius) * std::pow(ve * std::exp(-1.0 / 6.0), 3);
    EXPECT_NEAR(r.peak_heat_flux, q_star, 0.02 * q_star);
}

TEST(Phase15Entry, SuttonGravesConstantFromTheReport) {
    // K = 0.1112 kg/(s m^1.5 atm^0.5) for air (NASA TR R-376, Table II) with p_s = rho V^2 in atm
    // and H_s - H_w = V^2 / 2 gives k = K / (2 sqrt(101325)).
    EXPECT_NEAR(en::kSuttonGraves, 0.1112 / (2.0 * std::sqrt(101325.0)), 1e-15);
    EXPECT_NEAR(en::kSuttonGraves, 1.74e-4, 0.01e-4);  // the commonly quoted rounded value
}

TEST(Phase15Entry, AtmosphereAbove86KmVacuumOrIsothermal) {
    en::Options iso, vac;
    vac.upper_air = en::UpperAir::Vacuum;
    const double r86 = en::density(86e3, iso);
    EXPECT_NEAR(en::density(86e3 - 1.0, iso), r86, 1e-3 * r86);       // continuous at 86 km
    EXPECT_NEAR(en::density(86e3 + 1.0, iso), r86, 1e-3 * r86);
    EXPECT_GT(r86, 5e-6);                                               // USSA-1976: about 7e-6 kg/m^3
    EXPECT_LT(r86, 8e-6);
    EXPECT_NEAR(en::density(86e3 + 1.0, vac), 0.0, 0.0);
    EXPECT_LT(en::density(120e3, iso), 1e-7);
    EXPECT_GT(en::density(100e3, iso), en::density(110e3, iso));
}

TEST(Phase15Entry, EntV1_CorridorEdgesReproduceSkipOutAndTheLimit) {
    const State ref = equatorial(11'000.0);
    const en::Vehicle v;
    const en::Limits lim;
    const en::Options o;
    const en::Corridor c = en::corridor(ref, v, lim, o);
    ASSERT_TRUE(c.ok);
    ASSERT_TRUE(c.has_skip_boundary);
    // Lunar return, placeholder vehicle: measured -7.123 to -4.833 deg.
    EXPECT_GT(c.width_deg(), 1.5);
    EXPECT_LT(c.width_deg(), 3.0);
    const auto at = [&](double fpa_deg, double bank) { return en::fly(en::with_flight_path_angle(ref, fpa_deg * kDeg), bank, v, o); };
    // Shallow edge (lift down): just shallower skips out, just steeper is captured.
    EXPECT_TRUE(at(c.shallow_deg + 1e-3, std::numbers::pi).outcome == en::Outcome::SkippedOut);
    EXPECT_TRUE(at(c.shallow_deg - 1e-3, std::numbers::pi).outcome == en::Outcome::Captured);
    // Steep edge (lift up): just steeper exceeds the limit, just shallower stays within it.
    EXPECT_GT(at(c.steep_deg - 1e-3, 0.0).peak_g, lim.max_g);
    EXPECT_LT(at(c.steep_deg + 1e-3, 0.0).peak_g, lim.max_g);
    EXPECT_NEAR(c.steep_edge.peak_g, lim.max_g, 1e-3);
    EXPECT_TRUE(c.contains(-6.5) && !c.contains(-4.0) && !c.contains(-8.0));
}

TEST(Phase15Entry, CorridorBehavesAsEntryPhysicsSays) {
    const en::Limits lim;
    const en::Options o;
    // More lift widens the lunar-return corridor (a lift-down vehicle captures at shallower
    // angles; a lift-up one reaches the limit later).
    en::Vehicle lo, hi;
    lo.lift_to_drag = 0.2;
    hi.lift_to_drag = 0.4;
    const auto cl = en::corridor(equatorial(11'000.0), lo, lim, o);
    const auto ch = en::corridor(equatorial(11'000.0), hi, lim, o);
    ASSERT_TRUE(cl.ok && ch.ok);
    EXPECT_GT(ch.width_deg(), cl.width_deg());
    // LEO return (below orbital speed): no skip-out boundary; the steep edge is at the limit
    // (measured -6.59 deg for LEO against -7.12 deg for the lunar return).
    const auto leo = en::corridor(equatorial(7'800.0), en::Vehicle{}, lim, o);
    ASSERT_TRUE(leo.ok);
    EXPECT_FALSE(leo.has_skip_boundary);
    EXPECT_NEAR(leo.steep_edge.peak_g, lim.max_g, 1e-3);
    // A stricter deceleration limit narrows the corridor from the steep side only.
    en::Limits strict;
    strict.max_g = 6.0;
    const auto c6 = en::corridor(equatorial(11'000.0), en::Vehicle{}, strict, o);
    const auto c10 = en::corridor(equatorial(11'000.0), en::Vehicle{}, lim, o);
    ASSERT_TRUE(c6.ok && c10.ok);
    EXPECT_GT(c6.steep_deg, c10.steep_deg);
    EXPECT_NEAR(c6.shallow_deg, c10.shallow_deg, 1e-4);
}

TEST(Phase15Entry, P1503_UpperAirTreatmentMovesTheEdgesLittle) {
    // Vacuum above 86 km versus the isothermal continuation (deviation P15-03). Measured shifts:
    // 0.009 deg (steep) and 0.015 deg (shallow) for the lunar return.
    en::Options vac;
    vac.upper_air = en::UpperAir::Vacuum;
    const auto a = en::corridor(equatorial(11'000.0), en::Vehicle{}, en::Limits{}, vac);
    const auto b = en::corridor(equatorial(11'000.0), en::Vehicle{}, en::Limits{}, en::Options{});
    ASSERT_TRUE(a.ok && b.ok);
    EXPECT_LT(std::abs(a.steep_deg - b.steep_deg), 0.05);
    EXPECT_LT(std::abs(a.shallow_deg - b.shallow_deg), 0.05);
}

TEST(Phase15Entry, Ent01_FreeReturnAcceptedOnlyInsideItsOwnCorridor) {
    freereturn::Spec s;
    s.tli_tdb_s = timescale::tdb_from_tt(timescale::tt_from_utc({2027, 1, 10, 0, 0, 0.0}));
    const auto ok = freereturn::design(s);
    ASSERT_TRUE(ok.converged);
    const auto c = en::corridor(ok.analysis.entry.state, en::Vehicle{}, en::Limits{}, en::Options{});
    ASSERT_TRUE(c.ok);
    EXPECT_TRUE(c.contains(ok.analysis.entry.fpa_deg));  // -6.5 in about [-7.09, -4.81]
    s.entry_fpa_deg = -4.0;  // too shallow: a skip-out
    const auto shallow = freereturn::design(s);
    ASSERT_TRUE(shallow.converged);
    const auto c2 = en::corridor(shallow.analysis.entry.state, en::Vehicle{}, en::Limits{}, en::Options{});
    ASSERT_TRUE(c2.ok);
    EXPECT_FALSE(c2.contains(shallow.analysis.entry.fpa_deg));
}

TEST(Phase15Entry, TheAtmosphereTurnsWithTheEarth) {
    // At the equator the air moves east at omega_E (R + 120 km), about 474 m/s: an eastward entry
    // meets the air 948 m/s slower than a westward one at the same inertial speed, so it peaks
    // at a lower deceleration (measured at -7 deg, lift up: 9.42 g east, 10.06 g west). With the
    // atmosphere not turning they are the same.
    const State east = equatorial(11'000.0);
    const State west{east.r, -1.0 * east.v};
    const auto at = [](const State& s, const en::Options& o) {
        return en::fly(en::with_flight_path_angle(s, -7.0 * kDeg), 0.0, en::Vehicle{}, o).peak_g;
    };
    const en::Options turning;
    EXPECT_GT(at(west, turning), 1.04 * at(east, turning));
    en::Options still;
    still.rotating_atmosphere = false;
    EXPECT_NEAR(at(east, still), at(west, still), 1e-6 * at(east, still));
}

TEST(Phase15Entry, SkipOutIsDeclaredAsTheVehicleClimbsThroughTheInterface) {
    // A skip-out ends the flight at the first sample above the entry interface on the way up,
    // within one sample (0.5 s) of the crossing.
    const State ref = equatorial(11'000.0);
    const auto r = en::fly(en::with_flight_path_angle(ref, -4.0 * kDeg), std::numbers::pi, en::Vehicle{}, en::Options{});
    ASSERT_TRUE(r.outcome == en::Outcome::SkippedOut);
    const double h = std::sqrt(vtvl::core::dot(r.final_state.r, r.final_state.r)) - earth::kRadius;  // equatorial
    const double climb = vtvl::core::dot(r.final_state.r, r.final_state.v) / vtvl::core::norm(r.final_state.r);
    EXPECT_GT(h, 120e3);
    EXPECT_LT(h, 120e3 + climb * 0.5 + 1.0);
}
