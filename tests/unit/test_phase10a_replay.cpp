// Phase 10a: the replay recorder (decision P10-02). It must be transparent: the files it
// forwards to are unchanged by its presence, and it records every telemetry row.
// SOFTWARE tests (the file's content is checked in python/tests/test_replay.py).
#include <gtest/gtest.h>

#include <filesystem>
#include <sstream>
#include <string>

#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "sim/telemetry.hpp"

namespace {
const std::filesystem::path kSource = VTVL_SOURCE_DIR;
}

TEST(Phase10aReplay, RecorderIsTransparentAndRecordsEveryRow) {
    const auto sc = vtvl::sim::load_scenario(kSource / "config" / "scenarios" / "guided_landing.toml");
    std::ostringstream tel_a, nis_a, err_a, tel_b, nis_b, err_b;
    {
        vtvl::sim::CsvTelemetry tel(tel_a);
        vtvl::sim::CsvNavigation nav(nullptr, &nis_a, &err_a);
        (void)vtvl::sim::run_simulation(sc, &tel, nullptr, &nav);
    }
    vtvl::sim::CsvTelemetry tel(tel_b);
    vtvl::sim::CsvNavigation nav(nullptr, &nis_b, &err_b);
    vtvl::sim::ReplayRecorder rec(&tel, &nav);
    const auto res = vtvl::sim::run_simulation(sc, &rec, nullptr, &rec);
    EXPECT_TRUE(tel_a.str() == tel_b.str() && nis_a.str() == nis_b.str() && err_a.str() == err_b.str());
    std::size_t rows = 0;
    for (char c : tel_b.str()) {
        rows += c == '\n' ? 1 : 0;
    }
    EXPECT_TRUE(rec.samples() == rows - 1);  // minus the header
    std::ostringstream json;
    rec.write(json, sc, res);
    EXPECT_TRUE(json.str().find("\"schema\": \"vtvl-replay\"") != std::string::npos);
    EXPECT_TRUE(json.str().find("\"samples\": " + std::to_string(rows - 1)) != std::string::npos);
}

// Without inner sinks (either may be null) it still records.
TEST(Phase10aReplay, RecorderWorksWithoutInnerSinks) {
    const auto sc = vtvl::sim::load_scenario(kSource / "config" / "scenarios" / "hop_open_loop.toml");
    vtvl::sim::ReplayRecorder rec(nullptr, nullptr);
    (void)vtvl::sim::run_simulation(sc, &rec, nullptr, &rec);
    EXPECT_GT(rec.samples(), static_cast<std::size_t>(1000));
}
