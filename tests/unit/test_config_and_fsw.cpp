// Configuration reader (SIM-02) and flight-software checks (FSW-03).
#include <gtest/gtest.h>

#include <algorithm>

#include <cmath>
#include <limits>

#include <vector>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>

#include "fsw/command_validation.hpp"
#include "sim/scenario.hpp"
#include "sim/toml_subset.hpp"

using vtvl::sim::ConfigError;
using vtvl::sim::TomlDocument;

namespace {

// True if `f` throws ConfigError whose message contains `needle`.
template <typename F>
bool throws_mentioning(F&& f, const std::string& needle) {
    try {
        f();
    } catch (const ConfigError& e) {
        return std::string(e.what()).find(needle) != std::string::npos;
    }
    return false;
}

const std::filesystem::path kSource = VTVL_SOURCE_DIR;

}  // namespace

TEST(TomlSubset, ReadsTablesNumbersStringsBoolsAndArrays) {
    const auto d = TomlDocument::parse(
        "# comment\n"
        "name = \"hop # not a comment\"  # real comment\n"
        "n = 12\n"
        "[sim]\n"
        "dt = 1e-3\n"
        "neg = -3.5\n"
        "flag = true\n"
        "[sim.sub]\n"
        "v = [1.0, -2, 3.5e2]\n",
        "inline");
    EXPECT_TRUE(d.string("name") == "hop # not a comment");
    EXPECT_TRUE(d.integer("n") == 12);
    EXPECT_NEAR(d.number("sim.dt"), 1e-3, 0.0);
    EXPECT_NEAR(d.number("sim.neg"), -3.5, 0.0);
    EXPECT_TRUE(d.boolean("sim.flag"));
    const auto v = d.number_array("sim.sub.v", 3);
    EXPECT_NEAR(v[2], 350.0, 0.0);
    EXPECT_TRUE(d.unused_keys().empty());
}

TEST(TomlSubset, RejectsInvalidInputWithLineNumbers) {
    EXPECT_TRUE(throws_mentioning([] { (void)TomlDocument::parse("a = 1\na = 2\n", "f"); }, "f:2"));
    EXPECT_TRUE(throws_mentioning([] { (void)TomlDocument::parse("x = 1.\n", "f"); }, "not a supported"));
    EXPECT_TRUE(throws_mentioning([] { (void)TomlDocument::parse("s = \"open\n", "f"); }, "unterminated"));
    EXPECT_TRUE(throws_mentioning([] { (void)TomlDocument::parse("s = \"a\\qb\"\n", "f"); }, "unsupported escape"));
    EXPECT_TRUE(throws_mentioning([] { (void)TomlDocument::parse("[t]\n[t]\n", "f"); }, "defined twice"));
    EXPECT_TRUE(throws_mentioning([] { (void)TomlDocument::parse("a.b = 1\n", "f"); }, "dotted"));
}

TEST(TomlSubset, TypeErrorsNameTheKey) {
    const auto d = TomlDocument::parse("x = 1.5\ns = \"t\"\n", "f");
    EXPECT_TRUE(throws_mentioning([&] { (void)d.integer("x"); }, "'x' must be an integer"));
    EXPECT_TRUE(throws_mentioning([&] { (void)d.number("s"); }, "'s' must be a number"));
    EXPECT_TRUE(throws_mentioning([&] { (void)d.number("missing"); }, "'missing' is missing"));
}

TEST(Scenario, ShippedScenariosLoad) {
    for (const char* name : {"hop_open_loop.toml", "free_fall_constant_g.toml"}) {
        bool ok = true;
        try {
            (void)vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
        } catch (const std::exception& e) {
            ok = false;
            ADD_FAILURE() << name << ": " << e.what();
        }
        EXPECT_TRUE(ok);
    }
}

TEST(Scenario, UnknownKeyIsRejectedByName) {
    // Copy the real scenario into a temporary folder (never write into the
    // source tree), point it at the vehicle file by absolute path, add a typo.
    std::ifstream in(kSource / "config" / "scenarios" / "hop_open_loop.toml");
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::string rel = "\"../vehicles/h1.toml\"";
    text.replace(text.find(rel), rel.size(), "\"" + (kSource / "config" / "vehicles" / "h1.toml").generic_string() + "\"");
    text += "\n[extra]\nthrotle = 0.5\n";
    const auto tmp = std::filesystem::temp_directory_path() / "vtvl_test_unknown_key.toml";
    {
        std::ofstream out(tmp);
        out << text;
    }
    const bool named = throws_mentioning([&] { (void)vtvl::sim::load_scenario(tmp); }, "extra.throtle");
    std::filesystem::remove(tmp);
    EXPECT_TRUE(named);
}

// V-16 (FSW-03): NaN, out-of-range and over-rate commands are all rejected, and
// a rejected command is replaced by the last valid one (P6-01).
TEST(VerificationV16, InvalidCommandsAreRejectedAndTheLastValidCommandIsHeld) {
    const double period = 0.01;
    const double rate = 0.349;  // rad/s (20 deg/s)
    vtvl::fsw::CommandValidator val({0.4, 1.0, 0.1, rate, period});
    vtvl::interfaces::ActuatorCommand good;
    good.throttle = 0.8;
    good.gimbal_pitch_rad = rate * period;  // exactly one cycle's worth of motion
    auto v = val.validate(good);
    EXPECT_FALSE(v.rejected);

    struct Bad {
        const char* what;
        vtvl::interfaces::ActuatorCommand c;
    };
    std::vector<Bad> bad;
    const auto make = [&](auto f) {
        vtvl::interfaces::ActuatorCommand c = good;
        f(c);
        return c;
    };
    bad.push_back({"NaN throttle", make([](auto& c) { c.throttle = std::nan(""); })});
    bad.push_back({"infinite gimbal", make([](auto& c) { c.gimbal_yaw_rad = std::numeric_limits<double>::infinity(); })});
    bad.push_back({"NaN RCS", make([](auto& c) { c.rcs_roll_on_time_s = std::nan(""); })});
    bad.push_back({"throttle below min", make([](auto& c) { c.throttle = 0.3; })});
    bad.push_back({"throttle above max", make([](auto& c) { c.throttle = 1.01; })});
    bad.push_back({"gimbal beyond limit", make([](auto& c) { c.gimbal_pitch_rad = 0.11; })});
    bad.push_back({"gimbal over-rate", make([&](auto& c) { c.gimbal_pitch_rad += 1.01 * rate * period; })});
    bad.push_back({"yaw over-rate", make([&](auto& c) { c.gimbal_yaw_rad = -1.01 * rate * period; })});
    bad.push_back({"RCS longer than a cycle", make([](auto& c) { c.rcs_roll_on_time_s = 0.011; })});
    int rejected = 0;
    for (const auto& b : bad) {
        const auto r = val.validate(b.c);
        rejected += r.rejected ? 1 : 0;
        EXPECT_TRUE(r.rejected) << b.what;
        EXPECT_FALSE(r.reason.empty()) << b.what;
        // Held: the last valid command, not "engine off".
        EXPECT_NEAR(r.command.throttle, good.throttle, 0.0) << b.what;
        EXPECT_NEAR(r.command.gimbal_pitch_rad, good.gimbal_pitch_rad, 0.0) << b.what;
    }
    EXPECT_NEAR(rejected, static_cast<int>(bad.size()), 0);  // 100 % rejected

    vtvl::interfaces::ActuatorCommand off;  // engine off is always allowed
    off.throttle = 0.0;
    off.gimbal_pitch_rad = good.gimbal_pitch_rad;
    EXPECT_FALSE(val.validate(off).rejected);
    vtvl::interfaces::ActuatorCommand ramp = off;  // a ramp at exactly the rate limit passes
    for (int k = 0; k < 20; ++k) {
        ramp.gimbal_pitch_rad = std::min(0.1, ramp.gimbal_pitch_rad + rate * period);
        EXPECT_FALSE(val.validate(ramp).rejected) << k;
    }
}
