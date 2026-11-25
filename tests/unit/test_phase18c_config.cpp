// Phase 18c: the approved P18-06, P18-10 and P18-11 (docs/specs/P18_06_10_11_REVISION.md).
//   - SHA-256 (FIPS 180-4 example vectors) and the canonical effective configuration (P18-11);
//   - the C++ library defaults equal the scenario file (no undocumented defaults);
//   - termination reasons, ground contact by event with h_ref, arming, the landing exemption and
//     the step limit (P18-10);
//   - L4 analytical checks with the test-only model switches, and L5 convergence (P18-06).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <numbers>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/sha256.hpp"
#include "orbit/ascent.hpp"
#include "orbit/constants.hpp"
#include "orbit/elements.hpp"
#include "orbit/kepler.hpp"

namespace {

using namespace vtvl::orbit;
namespace as = vtvl::orbit::ascent;
using vtvl::core::Vec3;

bool ok_or_print(bool ok, const std::string& error) {
    if (!ok) std::fprintf(stderr, "  error: %s\n", error.c_str());
    return ok;
}

// "[table]" + "key" -> value text, for the plain lines of a TOML file (comments removed).
std::map<std::string, std::string> read_toml_lines(const std::string& rel) {
    std::ifstream in(std::string(VTVL_SOURCE_DIR) + "/" + rel);
    if (!in) throw std::runtime_error("cannot read " + rel);
    std::map<std::string, std::string> out;
    std::string line, section;
    while (std::getline(in, line)) {
        const auto hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        while (!line.empty() && (line.back() == ' ' || line.back() == '\r')) line.pop_back();
        if (line.empty()) continue;
        if (line[0] == '[') {
            section = line;
            continue;
        }
        const auto eq = line.find(" = ");
        if (eq == std::string::npos) continue;
        std::string key = line.substr(0, eq);
        while (!key.empty() && key.back() == ' ') key.pop_back();
        out[section + key] = line.substr(eq + 3);
    }
    return out;
}

double num(const std::map<std::string, std::string>& d, const std::string& k) { return std::stod(d.at(k)); }

// The sized vehicle with the scenario file's engine, aero and safety values; mission and options
// from the scenario file (how the Python wrapper builds the CLI arguments).
struct Scenario {
    as::Vehicle v;
    as::Mission m;
    as::Options o;
};

Scenario from_files() {
    const auto z = read_toml_lines("config/vehicles/expansion_sized.toml");
    const auto s = read_toml_lines("config/ascent/expansion_ascent.toml");
    Scenario r;
    r.v.payload = num(z, "[assumptions]payload");
    r.v.booster = {num(z, "[booster]dry_kg"), num(z, "[booster]propellant_kg"), num(z, "[booster]reserve_kg"),
                   num(z, "[assumptions]booster_isp_sl"), num(z, "[assumptions]booster_isp_vac")};
    r.v.ship = {num(z, "[spacecraft]dry_kg"), num(z, "[spacecraft]propellant_kg"), num(z, "[spacecraft]reserve_kg"),
                num(z, "[assumptions]ship_isp_sl"), num(z, "[assumptions]ship_isp_vac")};
    r.v.booster_tw = num(s, "[engine]booster_tw");
    r.v.ship_tw = num(s, "[engine]ship_tw");
    r.v.max_accel_g = num(s, "[engine]max_accel_g");
    r.v.throttle_min = num(s, "[engine]throttle_min");
    r.v.throttle_max = num(s, "[engine]throttle_max");
    const double q = num(s, "[engine]q_limit_pa");
    r.v.q_limit = q < 0.0 ? as::kInf : q;
    r.v.diameter = num(s, "[aero]diameter_m");
    {
        std::string t = s.at("[aero]cd_mach");
        for (char& ch : t) {
            if (ch == '[' || ch == ']' || ch == ',') ch = ' ';
        }
        std::istringstream is(t);
        std::vector<double> xs;
        for (double x; is >> x;) xs.push_back(x);
        r.v.cd_mach.clear();
        for (std::size_t i = 0; i + 1 < xs.size(); i += 2) r.v.cd_mach.emplace_back(xs[i], xs[i + 1]);
    }
    r.v.ground_ref_offset = num(s, "[safety]ground_ref_offset_m");
    r.m.latitude_deg = num(s, "[mission]latitude_deg");
    r.m.target_radius = earth::kRadius + num(s, "[mission]target_altitude_m");
    r.m.inclination_deg = num(s, "[mission]inclination_deg");
    r.m.pitchover_speed = num(s, "[guidance]pitchover_speed_mps");
    r.m.separation_delay = num(s, "[staging]separation_delay_s");
    r.m.separation_dv = num(s, "[staging]separation_dv_mps");
    r.m.staging_coast = num(s, "[staging]staging_coast_s");
    r.m.min_clearance = num(s, "[staging]min_clearance_m");
    r.m.ignition_max_q = num(s, "[staging]ignition_max_q_pa");
    r.m.max_ignition_wait = num(s, "[staging]max_ignition_wait_s");
    r.o.kick_min = num(s, "[guidance]kick_min_deg");
    r.o.kick_max = num(s, "[guidance]kick_max_deg");
    r.o.kick_step = num(s, "[guidance]kick_step_deg");
    r.o.kick_tol = num(s, "[guidance]kick_tol_deg");
    r.o.max_steps_per_second = num(s, "[safety]max_steps_per_second");
    r.o.rtol = num(s, "[numerics]rtol");
    r.o.atol = num(s, "[numerics]atol");
    r.o.sample = num(s, "[numerics]sample_s");
    r.o.tolerance_scale = num(s, "[numerics]tolerance_scale");
    return r;
}

const as::Steering kNear{3.16, 0.5385, -1.989e-3, -0.01236, 308.02};

}  // namespace

// --- P18-11 ----------------------------------------------------------------------------------

TEST(Phase18cConfig, Sha256MatchesTheFips180ExampleVectors) {
    using vtvl::core::sha256_hex;
    EXPECT_TRUE(sha256_hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    EXPECT_TRUE(sha256_hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    EXPECT_TRUE(sha256_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
                "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    EXPECT_TRUE(sha256_hex(std::string(1'000'000, 'a')) ==
                "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    // The padding boundaries: 55, 56 and 64 bytes.
    EXPECT_TRUE(sha256_hex(std::string(55, 'a')) == "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318");
    EXPECT_TRUE(sha256_hex(std::string(56, 'a')) == "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a");
    EXPECT_TRUE(sha256_hex(std::string(64, 'a')) == "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb");
}

TEST(Phase18cConfig, LibraryDefaultsEqualTheScenarioFile) {
    // No undocumented defaults: the struct defaults (used only by the C++ unit tests) are the
    // scenario file's values; the CLI has none.
    const Scenario f = from_files();
    const as::Vehicle dv;
    const as::Mission dm;
    const as::Options dopt;
    as::Vehicle v = f.v;  // the masses come from the sizing file, not from defaults
    v.payload = dv.payload;
    v.booster = dv.booster;
    v.ship = dv.ship;
    EXPECT_TRUE(as::canonical_configuration(v, f.m, f.o) == as::canonical_configuration(dv, dm, dopt));
}

TEST(Phase18cConfig, CanonicalConfigurationIsSortedAndItsHashFollowsEveryValue) {
    const Scenario f = from_files();
    const std::string text = as::canonical_configuration(f.v, f.m, f.o);
    std::vector<std::string> keys;
    std::istringstream is(text);
    for (std::string line; std::getline(is, line);) keys.push_back(line.substr(0, line.find('=')));
    EXPECT_TRUE(keys.size() == 43);
    for (std::size_t i = 1; i < keys.size(); ++i) EXPECT_TRUE(keys[i - 1] < keys[i]);
    EXPECT_TRUE(text.find("q_limit_pa=inf\n") != std::string::npos);
    EXPECT_TRUE(text.find("cd_mach=0:0.5\n") != std::string::npos);
    const std::string h0 = as::configuration_sha256(f.v, f.m, f.o);
    EXPECT_TRUE(h0.size() == 64);
    // Changing any one value changes the hash.
    std::vector<std::string> seen{h0};
    const auto differs = [&](const as::Vehicle& v, const as::Mission& m, const as::Options& o) {
        const std::string h = as::configuration_sha256(v, m, o);
        for (const auto& x : seen) {
            if (x == h) return false;
        }
        seen.push_back(h);
        return true;
    };
    {
        auto v = f.v;
        v.throttle_min = 0.41;
        EXPECT_TRUE(differs(v, f.m, f.o));
    }
    {
        auto m = f.m;
        m.staging_coast = 3.0000000001;
        EXPECT_TRUE(differs(f.v, m, f.o));
    }
    {
        auto o = f.o;
        o.rtol = 1e-11;
        EXPECT_TRUE(differs(f.v, f.m, o));
    }
    {
        auto o = f.o;
        o.j2 = false;
        EXPECT_TRUE(differs(f.v, f.m, o));
    }
    {
        auto v = f.v;
        v.cd_mach = {{0.0, 0.5}, {1.0, 0.6}};
        EXPECT_TRUE(differs(v, f.m, f.o));
    }
}

TEST(Phase18cConfig, InvalidInputsAreRefusedByTheLibrary) {
    const Scenario f = from_files();
    const auto refused = [](auto&& fn) {
        try {
            fn();
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    {
        auto m = f.m;
        m.staging_coast = 0.5;
        m.separation_delay = 1.0;
        EXPECT_TRUE(refused([&] { m.validate(); }));
    }
    {
        auto v = f.v;
        v.throttle_min = 0.9;
        v.throttle_max = 0.8;
        EXPECT_TRUE(refused([&] { v.validate(); }));
    }
    {
        auto v = f.v;
        v.ground_ref_offset = -1.0;
        EXPECT_TRUE(refused([&] { v.validate(); }));
    }
    {
        auto o = f.o;
        o.max_steps_per_second = 0.0;
        EXPECT_TRUE(refused([&] { o.validate(); }));
    }
    {
        auto o = f.o;
        o.kick_min = 5.0;
        o.kick_max = 4.0;
        EXPECT_TRUE(refused([&] { o.validate(); }));
    }
    {
        auto m = f.m;
        m.latitude_deg = 95.0;
        EXPECT_TRUE(refused([&] { m.validate(); }));
    }
}

// --- P18-10 ----------------------------------------------------------------------------------

TEST(Phase18cGround, ContactIsAnEventLocatedOnTheTerrain) {
    // A kick of 8 deg flies the booster into the ground (measured: about 134.7 s). The contact is
    // located between samples, at height h_ref = 0 to 1e-6 m.
    const Scenario f = from_files();
    as::Steering s = kNear;
    s.kick_deg = 8.0;
    const auto fl = as::fly(f.v, f.m, s, f.o);
    EXPECT_TRUE(!fl.ok);
    EXPECT_TRUE(fl.termination == as::Termination::GroundImpact);
    EXPECT_TRUE(fl.termination_phase == as::Phase::GravityTurn);
    EXPECT_NEAR(fl.termination_height, 0.0, 1e-6);
    const double frac = fl.termination_time - std::floor(fl.termination_time);
    EXPECT_GT(std::min(frac, 1.0 - frac), 1e-6);  // inside a 1 s interval, not on a sample
    EXPECT_GT(fl.steps, 0);
    EXPECT_GT(fl.evaluations, fl.steps);
    // h_ref > 0: contact earlier, where the CoM is h_ref above the terrain.
    // (100 m: below the 281 m where the rule is armed, so the descent crosses it.)
    as::Vehicle raised = f.v;
    raised.ground_ref_offset = 100.0;
    const auto early = as::fly(raised, f.m, s, f.o);
    EXPECT_TRUE(early.termination == as::Termination::GroundImpact);
    EXPECT_LT(early.termination_time, fl.termination_time);
    EXPECT_GT(early.termination_time, fl.t_pitchover);
    EXPECT_NEAR(early.termination_height, 100.0, 1e-6);
}

TEST(Phase18cGround, ArmedAfterTheVerticalRiseAndNotInALanding) {
    const Scenario f = from_files();
    // The rule's phases (P18-10): not on the pad (vertical rise), never in a landing phase.
    EXPECT_TRUE(!as::ground_rule_applies(as::Phase::Vertical));
    EXPECT_TRUE(!as::ground_rule_applies(as::Phase::Landing));
    for (const auto p : {as::Phase::PitchOver, as::Phase::GravityTurn, as::Phase::Coast, as::Phase::IgnitionWait,
                         as::Phase::Spacecraft}) {
        EXPECT_TRUE(as::ground_rule_applies(p));
    }
    // The nominal ascent is lowest when the rule is armed (the end of the vertical rise).
    const auto nominal = as::fly(f.v, f.m, kNear, f.o, true);
    ASSERT_TRUE(ok_or_print(nominal.ok, nominal.error));
    double h_arm = 0.0;
    for (const auto& smp : nominal.log) {
        if (smp.phase == as::Phase::Vertical) h_arm = smp.altitude;
    }
    EXPECT_GT(h_arm, 100.0);
    // Boundaries: h_ref 1 m below that height does not trigger; 1 m above triggers at once.
    as::Vehicle below = f.v;
    below.ground_ref_offset = h_arm - 1.0;
    EXPECT_TRUE(as::fly(below, f.m, kNear, f.o).termination == as::Termination::Cutoff);
    as::Vehicle above = f.v;
    above.ground_ref_offset = h_arm + 1.0;
    const auto hit = as::fly(above, f.m, kNear, f.o);
    EXPECT_TRUE(hit.termination == as::Termination::GroundImpact);
    EXPECT_NEAR(hit.termination_time, nominal.t_vertical, 1e-12);
}

TEST(Phase18cGround, StepLimitEndsTheFlightAndIsNeverReachedNominally) {
    Scenario f = from_files();
    const auto nominal = as::fly(f.v, f.m, kNear, f.o);
    ASSERT_TRUE(ok_or_print(nominal.ok, nominal.error));
    // Measured work: far below the 200,000 steps per second limit.
    EXPECT_LT(static_cast<double>(nominal.steps) / nominal.t_cutoff, 1000.0);
    f.o.max_steps_per_second = 1.0;  // 3 steps per 1 s interval (the floor): too few at rtol 1e-13
    f.o.rtol = 1e-13;
    const auto cut = as::fly(f.v, f.m, kNear, f.o);
    EXPECT_TRUE(!cut.ok);
    EXPECT_TRUE(cut.termination == as::Termination::StepLimitExceeded);
    EXPECT_TRUE(cut.error.find("step limit") != std::string::npos);
    EXPECT_GT(cut.steps + cut.rejected, 2);
}

TEST(Phase18cGround, EveryTerminationReasonIsProduced) {
    const Scenario f = from_files();
    std::map<as::Termination, bool> seen;
    seen[as::fly(f.v, f.m, kNear, f.o).termination] = true;  // CUTOFF
    {
        as::Steering s = kNear;
        s.kick_deg = 8.0;
        seen[as::fly(f.v, f.m, s, f.o).termination] = true;  // GROUND_IMPACT
    }
    {
        Scenario g = f;
        g.o.max_steps_per_second = 1.0;
        g.o.rtol = 1e-13;
        seen[as::fly(g.v, g.m, kNear, g.o).termination] = true;  // STEP_LIMIT_EXCEEDED
    }
    {
        as::Vehicle v = f.v;
        v.max_accel_g = 2.0;
        as::Steering climb = kNear;
        climb.b = 0.0;
        climb.t_cut = 400.0;
        seen[as::fly(v, f.m, climb, f.o).termination] = true;  // PROPELLANT_DEPLETED
    }
    {
        as::Mission m = f.m;
        m.min_clearance = 1000.0;
        seen[as::fly(f.v, m, kNear, f.o).termination] = true;  // IGNITION_CONDITIONS_NOT_MET
    }
    {
        // Test model (no gravity, air or rotation): the velocity only approaches the tilted
        // thrust, so the pitch-over's event never occurs before the ascent propellant is used.
        Scenario g = f;
        g.o.gravity = false;
        g.o.atmosphere = false;
        g.o.earth_rotation = false;
        seen[as::fly(g.v, g.m, kNear, g.o).termination] = true;  // PHASE_EVENT_NOT_REACHED
    }
    {
        as::Steering s = kNear;
        s.t_cut = 400.0;
        seen[as::fly(f.v, f.m, s, f.o).termination] = true;  // INVALID_INPUT (cutoff impossible)
    }
    for (const auto t : {as::Termination::Cutoff, as::Termination::GroundImpact, as::Termination::StepLimitExceeded,
                         as::Termination::PropellantDepleted, as::Termination::IgnitionConditionsNotMet,
                         as::Termination::PhaseEventNotReached, as::Termination::InvalidInput}) {
        EXPECT_TRUE(ok_or_print(seen.count(t) == 1, as::to_string(t)));
    }
}

// --- P18-06 L4: analytical checks (test-only model switches) ----------------------------------

TEST(Phase18cAnalytic, GravityFreeVacuumBurnFollowsTheRocketEquationWithNoLosses) {
    Scenario f = from_files();
    f.o.gravity = false;
    f.o.atmosphere = false;
    f.o.earth_rotation = false;
    f.v.max_accel_g = 100.0;  // no throttling: constant flow
    const Vec3 u{0.0, 0.0, 1.0};
    const as::Y y0{7.0e6, 0.0, 0.0, 0.0, 0.0, 100.0, 600e3, 0.0, 0.0, 0.0, 0.0};
    const double mdot = 1500.0;
    const auto y1 = as::fly_fixed(f.v, f.o, f.v.ship, mdot, u, y0, 0.0, 200.0);
    const double dv = f.v.ship.isp_vac * as::kG0 * std::log(y0[6] / y1[6]);
    EXPECT_NEAR(y1[6], y0[6] - mdot * 200.0, 1e-6);
    EXPECT_NEAR(y1[5] - y0[5], dv, 1e-9 * dv);
    EXPECT_NEAR(y1[7], dv, 1e-9 * dv);   // ideal dv
    EXPECT_NEAR(y1[8], 0.0, 1e-12);      // no gravity loss
    EXPECT_NEAR(y1[9], 0.0, 1e-12);      // no drag loss
    EXPECT_NEAR(y1[10], 0.0, 1e-9);      // thrust along v: no steering loss
}

TEST(Phase18cAnalytic, VerticalVacuumBurnHasNoSteeringLossAndClosesTheIdentity) {
    Scenario f = from_files();
    f.o.j2 = false;
    f.o.atmosphere = false;
    f.o.earth_rotation = false;
    f.v.max_accel_g = 100.0;
    const double r0 = earth::kRadius + 100e3;
    const as::Y y0{r0, 0.0, 0.0, 1.0, 0.0, 0.0, 600e3, 0.0, 0.0, 0.0, 0.0};
    // 3000 kg/s: thrust acceleration 18.4 m/s^2 at the start, above gravity, so v stays outward.
    const auto y1 = as::fly_fixed(f.v, f.o, f.v.ship, 3000.0, Vec3{1.0, 0.0, 0.0}, y0, 0.0, 150.0);
    EXPECT_NEAR(y1[10], 0.0, 1e-9);                   // radial thrust, radial velocity
    EXPECT_NEAR(y1[1], 0.0, 1e-9);                    // stays on the x axis
    EXPECT_GT(y1[8], 0.0);                            // gravity loss = integral of mu / r^2
    EXPECT_NEAR(y1[7] - (y1[8] + y1[9] + y1[10]), y1[3] - y0[3], 1e-6);
    EXPECT_LT(y1[8], earth::kMu / (r0 * r0) * 150.0);  // r grows, so less than g(r0) x 150 s
}

TEST(Phase18cAnalytic, CoastAfterInsertionStaysCircularAndMatchesKepler) {
    // AV-1 analytical check: the solved cutoff state, coasted for one period with J2 off (and no
    // air, as above 86 km), is a two-body circle to the insertion tolerances, and the numerical
    // coast matches the exact Kepler propagation.
    Scenario f = from_files();
    const auto s = as::solve_for_kick(f.v, f.m, f.o, [&] {
        as::Steering g = as::first_guess(f.v);
        g.kick_deg = 3.162;
        return g;
    }());
    ASSERT_TRUE(ok_or_print(s.ok, s.error));
    const as::Y yc = s.flight.y_cutoff;
    as::Options two_body = f.o;
    two_body.j2 = false;
    two_body.atmosphere = false;
    const Vec3 r0{yc[0], yc[1], yc[2]};
    const Vec3 v0{yc[3], yc[4], yc[5]};
    const double period = 2.0 * std::numbers::pi * std::sqrt(std::pow(norm(r0), 3) / earth::kMu);
    double rmin = norm(r0);
    double rmax = norm(r0);
    as::Y y = yc;
    for (int i = 1; i <= 20; ++i) {
        y = as::fly_fixed(f.v, two_body, f.v.ship, 0.0, Vec3{1.0, 0.0, 0.0}, y, period * (i - 1) / 20.0, period * i / 20.0);
        const double rr = std::hypot(y[0], y[1], y[2]);
        rmin = std::min(rmin, rr);
        rmax = std::max(rmax, rr);
    }
    EXPECT_LT(rmax - rmin, 1.0);  // eccentricity from the tolerances: about 3e-8, i.e. 0.2 m
    const auto exact = kepler_propagate({r0, v0}, period, earth::kMu);
    EXPECT_LT(norm(exact.r - Vec3{y[0], y[1], y[2]}), 1e-3);
}

// --- P18-06 L5: numerical convergence (full validation) ---------------------------------------

// Full validation (T-01): a campaign or sweep; runs with ctest -L full (CI runs it).
TEST(Phase18cConvergence, Full_ResultsDoNotDependOnTheNumericalSettings) {
    const Scenario f = from_files();
    as::Steering g = as::first_guess(f.v);
    g.kick_deg = 3.162;
    const auto solve_with = [&](const as::Options& o) {
        const auto s = as::solve_for_kick(f.v, f.m, o, g);
        EXPECT_TRUE(ok_or_print(s.ok, s.error));
        return s;
    };
    as::Options ref = f.o;
    ref.rtol = 1e-12;
    const auto r = solve_with(ref);
    const auto loss = [](const as::Solution& s) {
        return s.flight.gravity_loss() + s.flight.drag_loss() + s.flight.steering_loss();
    };
    // Integrator tolerance.
    for (const double rtol : {1e-8, 1e-9, 1e-10, 1e-11}) {
        as::Options o = f.o;
        o.rtol = rtol;
        const auto s = solve_with(o);
        EXPECT_LT(std::abs(s.margin - r.margin), 1.0);
        EXPECT_LT(std::abs(loss(s) - loss(r)), 0.01);
    }
    // Sample interval (event bracketing and peak sampling; peaks are refined).
    for (const double sample : {0.5, 2.0}) {
        as::Options o = f.o;
        o.sample = sample;
        const auto s = solve_with(o);
        EXPECT_LT(std::abs(s.flight.max_accel_g - r.flight.max_accel_g), 1e-6 * r.flight.max_accel_g);
        EXPECT_LT(std::abs(s.flight.max_q - r.flight.max_q), 1e-6 * r.flight.max_q);
        EXPECT_LT(std::abs(s.margin - r.margin), 1.0);
    }
    // AV-1 tolerances 10 times tighter and looser.
    for (const double scale : {0.1, 10.0}) {
        as::Options o = f.o;
        o.tolerance_scale = scale;
        const auto s = solve_with(o);
        EXPECT_LT(std::abs(s.margin - r.margin), 1.0);
        EXPECT_LT(std::abs(loss(s) - loss(r)), 0.01);
    }
}
