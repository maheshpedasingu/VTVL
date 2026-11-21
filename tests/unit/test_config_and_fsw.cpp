// Configuration reader (SIM-02) and flight-software checks (FSW-03).
#include <gtest/gtest.h>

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

TEST(CommandValidation, RejectsUnsafeCommandsAndPassesValidOnes) {
    const vtvl::fsw::CommandLimits lim{0.4, 1.0, 0.1};
    vtvl::interfaces::ActuatorCommand c;
    c.throttle = 0.7;
    EXPECT_FALSE(vtvl::fsw::validate_command(c, lim).rejected);
    c.throttle = 0.0;
    EXPECT_FALSE(vtvl::fsw::validate_command(c, lim).rejected);  // engine off is always allowed
    c.throttle = 0.2;
    EXPECT_TRUE(vtvl::fsw::validate_command(c, lim).rejected);  // below minimum throttle
    c.throttle = std::numeric_limits<double>::quiet_NaN();
    const auto v = vtvl::fsw::validate_command(c, lim);
    EXPECT_TRUE(v.rejected);
    EXPECT_NEAR(v.command.throttle, 0.0, 0.0);  // safe state: engine off
    c.throttle = 0.7;
    c.gimbal_pitch_rad = 0.1;
    EXPECT_FALSE(vtvl::fsw::validate_command(c, lim).rejected);  // exactly at the limit
    c.gimbal_yaw_rad = -0.11;
    const auto g = vtvl::fsw::validate_command(c, lim);
    EXPECT_TRUE(g.rejected);  // beyond the gimbal limit
    EXPECT_NEAR(g.command.gimbal_pitch_rad, 0.0, 0.0);  // safe state: gimbal centred
    EXPECT_NEAR(g.command.gimbal_yaw_rad, 0.0, 0.0);
}
