// Phase 9b: the flight software as its own process (software in the loop). Reply,
// Hello and Failure messages; in-process and SIL runs give identical results (FM-12);
// the command deadline (FM-08); errors on both sides. Decisions P9-06 to P9-09.
// SOFTWARE tests. The SIL tests start the vtvl_fsw program built with these tests.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "fsw/fsw_wire.hpp"
#include "interfaces/wire.hpp"
#include "sim/executive.hpp"
#include "sim/flight_computer.hpp"
#include "sim/scenario.hpp"
#include "sim/telemetry.hpp"

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;
const std::filesystem::path kFswExe = VTVL_FSW_EXE;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

std::uint64_t bits(double v) {
    std::uint64_t b = 0;
    std::memcpy(&b, &v, sizeof v);
    return b;
}

bool has_event(const vtvl::sim::RunResult& r, const std::string& needle) {
    for (const auto& e : r.events) {
        if (e.name.find(needle) != std::string::npos) {
            return true;
        }
    }
    return false;
}

// A copy of guided_landing.toml in a temporary folder with extra lines, its vehicle
// file named by absolute path.
std::filesystem::path temp_scenario(const std::string& name, const std::string& extra) {
    std::ifstream in(kSource / "config" / "scenarios" / "guided_landing.toml", std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    std::string text = ss.str();
    const std::string rel = "vehicle_file = \"../vehicles/h1.toml\"";
    const auto at = text.find(rel);
    if (at == std::string::npos) {
        throw std::runtime_error("guided_landing.toml: vehicle_file line not found");
    }
    text.replace(at, rel.size(),
                 "vehicle_file = \"" + (kSource / "config" / "vehicles" / "h1.toml").generic_string() + "\"");
    const auto dir = std::filesystem::temp_directory_path() / "vtvl_phase9b";
    std::filesystem::create_directories(dir);
    const auto path = dir / name;
    std::ofstream(path, std::ios::binary) << text << '\n' << extra << '\n';
    return path;
}

struct Recorded {
    vtvl::sim::RunResult result;
    std::string telemetry, nis, nees;
};

Recorded run(const vtvl::sim::Scenario& sc) {
    Recorded r;
    std::ostringstream tel, nis, nees;
    vtvl::sim::CsvTelemetry sink(tel);
    vtvl::sim::CsvNavigation nav(nullptr, &nis, &nees);
    r.result = vtvl::sim::run_simulation(sc, &sink, nullptr, &nav);
    r.telemetry = tel.str();
    r.nis = nis.str();
    r.nees = nees.str();
    return r;
}

void expect_identical(const Recorded& a, const Recorded& b) {
    EXPECT_TRUE(a.telemetry == b.telemetry);
    EXPECT_TRUE(a.nis == b.nis);
    EXPECT_TRUE(a.nees == b.nees);
    EXPECT_TRUE(a.result.termination == b.result.termination);
    EXPECT_TRUE(bits(a.result.t_end_s) == bits(b.result.t_end_s));
    ASSERT_EQ(a.result.events.size(), b.result.events.size());
    for (std::size_t i = 0; i < a.result.events.size(); ++i) {
        EXPECT_TRUE(a.result.events[i].name == b.result.events[i].name);
        EXPECT_TRUE(bits(a.result.events[i].t_s) == bits(b.result.events[i].t_s));
    }
    EXPECT_TRUE(a.result.touchdown.within_limits == b.result.touchdown.within_limits);
    EXPECT_TRUE(bits(a.result.touchdown.vertical_speed_m_s) == bits(b.result.touchdown.vertical_speed_m_s));
}

}  // namespace

// The reply carries the command and all telemetry bit for bit, including NIS records
// of each sensor and event texts.
TEST(Phase9bSil, ReplyRoundTripIsBitExact) {
    vtvl::fsw::FswOutput o;
    o.command.seq = 77;
    o.command.sensor_seq = 78;
    o.command.throttle = 0.7;
    o.command.phase = vtvl::interfaces::FlightPhase::TerminalDescent;
    o.nav.valid = true;
    o.nav.t_s = -0.0;
    o.nav.r_L = {1.0 / 3.0, 2.0, std::numeric_limits<double>::quiet_NaN()};
    o.nav.q_LB = {0.5, 0.5, -0.5, 0.5};
    o.nav.accel_axial_coupling = {1e-9, -1e-9, 0.0};
    for (std::size_t i = 0; i < o.nav.P.a.size(); ++i) {
        o.nav.P.a[i] = 1.0 / static_cast<double>(i + 1);
    }
    o.nav.nis.push_back({"baro", 1.0, 0.5, 1, true, -1.0});
    o.nav.nis.push_back({"gnss", 2.0, 7.5, 6, false, 3.25});
    o.nav.nis.push_back({"altimeter", 3.0, 0.1, 1, true, -1.0});
    o.control.attitude_error_B = {0.01, -0.02, 0.03};
    o.control.allocation.roll_saturated = true;
    o.control.allocation.rate_scale = 0.5;
    o.setpoint.q_LB_ref = {1.0, 0.0, 0.0, 0.0};
    o.setpoint.engaged = true;
    o.predicted_apogee_m = 501.25;
    o.events = {"guidance A -> B: because", "", std::string(300, 'x')};
    const auto bytes = vtvl::fsw::encode_reply(o);
    const auto d = vtvl::fsw::decode_reply(bytes);
    ASSERT_TRUE(d.ok);
    EXPECT_TRUE(vtvl::fsw::encode_reply(d.value) == bytes);
    const auto& q = d.value;
    EXPECT_TRUE(q.command.seq == 77 && q.command.sensor_seq == 78 && q.command.throttle == 0.7);
    EXPECT_TRUE(bits(q.nav.t_s) == bits(-0.0) && std::isnan(q.nav.r_L.z) && q.nav.r_L.x == 1.0 / 3.0);
    EXPECT_TRUE(q.nav.P.a == o.nav.P.a);
    ASSERT_EQ(q.nav.nis.size(), static_cast<std::size_t>(3));
    EXPECT_TRUE(std::strcmp(q.nav.nis[1].sensor, "gnss") == 0 && q.nav.nis[1].dof == 6 &&
                !q.nav.nis[1].accepted && q.nav.nis[1].nis_velocity == 3.25);
    EXPECT_TRUE(std::strcmp(q.nav.nis[2].sensor, "altimeter") == 0);
    EXPECT_TRUE(q.control.allocation.roll_saturated && q.control.allocation.rate_scale == 0.5);
    EXPECT_TRUE(q.setpoint.engaged && !q.setpoint.thrust_expected && q.predicted_apogee_m == 501.25);
    EXPECT_TRUE(q.events == o.events);
}

// Malformed replies and other frames are rejected with a reason.
TEST(Phase9bSil, BadRepliesAreRejected) {
    vtvl::fsw::FswOutput o;
    o.nav.nis.push_back({"lidar", 1.0, 0.5, 1, true, -1.0});  // no code for this sensor
    EXPECT_FALSE(vtvl::fsw::decode_reply(vtvl::fsw::encode_reply(o)).ok);

    vtvl::fsw::FswOutput e;
    e.events = {std::string(5000, 'y')};  // cut at the string limit when written
    const auto d = vtvl::fsw::decode_reply(vtvl::fsw::encode_reply(e));
    ASSERT_TRUE(d.ok);
    EXPECT_TRUE(d.value.events[0].size() == vtvl::interfaces::kMaxStringBytes);

    const auto hello = vtvl::interfaces::encode(vtvl::interfaces::Hello{11, 22});
    EXPECT_FALSE(vtvl::fsw::decode_reply(hello).ok);
    const auto h = vtvl::interfaces::decode_hello(hello);
    EXPECT_TRUE(h.ok && h.value.scenario_hash == 11 && h.value.vehicle_hash == 22);
    const auto f = vtvl::interfaces::decode_failure(vtvl::interfaces::encode_failure("filter diverged"));
    EXPECT_TRUE(f.ok && f.value == "filter diverged");

    std::uint8_t header[12] = {0x56, 0x54, 0x56, 0x4C, 1, 0, 3, 0, 0xFF, 0xFF, 0xFF, 0x7F};  // 2 GB payload
    EXPECT_TRUE(vtvl::interfaces::wire::read_header(header).error == "payload length over the limit");
    header[0] = 0;
    EXPECT_TRUE(vtvl::interfaces::wire::read_header(header).error == "bad magic");
}

// FM-12: the same scenario with the flight software in this process and in its own
// process gives identical telemetry, navigation records, events and touchdown, bit for
// bit. A guided landing (realistic sensors) and the engine-fault landing (the fault
// monitor detects and responds).
TEST(Phase9bSil, SilMatchesInProcessBitForBit) {
    for (const char* name : {"guided_landing.toml", "guided_landing_engine_fault.toml"}) {
        auto sc = scenario(name);
        const Recorded in_process = run(sc);
        sc.fsw_process = kFswExe;
        const Recorded sil = run(sc);
        expect_identical(in_process, sil);
        EXPECT_TRUE(in_process.result.touchdown.within_limits);
    }
}

// A flight-software exception inside the process arrives as a Failure carrying the
// exception's text; the event is "flight_software_failed: <text>", the same form as
// in-process (both use what()). Triggered by vtvl_fsw's --test-throw-at hook, at the
// place where the flight software runs.
TEST(Phase9bSil, FlightSoftwareExceptionArrivesAsAFailure) {
    auto sc = scenario("guided_landing.toml");
    sc.fsw_process = kFswExe;
    sc.fsw_process_args = {"--test-throw-at", "1000"};
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    bool found = false;
    for (const auto& e : r.events) {
        if (e.name == "flight_software_failed: test exception (--test-throw-at)") {
            found = true;
            EXPECT_NEAR(e.t_s, 9.99, 1e-9);
        }
    }
    EXPECT_TRUE(found);
}

// FM-08: a flight computer that stops answering misses the command deadline; the run
// records flight_software_failed at that cycle, the process is stopped, and the run
// goes on with the actuators holding the last command (no further flight-software
// events).
TEST(Phase9bSil, HungFlightComputerMissesTheDeadline) {
    auto sc = scenario("guided_landing.toml");
    sc.fsw_process = kFswExe;
    sc.fsw_process_args = {"--test-hang-at", "1500"};  // packet 1500: t = 14.99 s, in the ascent
    sc.fsw_deadline_s = 0.3;
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double t_fail = -1.0;
    int failures = 0;
    for (const auto& e : r.events) {
        if (e.name.rfind("flight_software_failed: no reply within the 0.300 s command deadline", 0) == 0) {
            t_fail = e.t_s;
        }
        failures += e.name.rfind("flight_software_failed", 0) == 0 ? 1 : 0;
    }
    EXPECT_TRUE(failures == 1);  // recorded once; the flight computer is not asked again
    EXPECT_NEAR(t_fail, 14.99, 1e-9);
    for (const auto& e : r.events) {
        EXPECT_FALSE(e.t_s > t_fail && e.name.rfind("guidance", 0) == 0);
    }
    EXPECT_LT(wall, 10.0);  // the deadline (0.3 s), not the 20 s startup limit or a hang, ended the wait
}

// FM-08: a flight computer that exits without answering is a failure with its exit code.
TEST(Phase9bSil, CrashedFlightComputerIsRecorded) {
    auto sc = scenario("guided_landing.toml");
    sc.fsw_process = kFswExe;
    sc.fsw_process_args = {"--test-exit-at", "300"};
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(has_event(r, "flight_software_failed: flight-software process ended without a reply (exit code 4)"));
}

// The simulator refuses a flight computer that loaded different files (P9-06): here
// the scenario file changes after the simulator loaded it.
TEST(Phase9bSil, ConfigurationMismatchIsRefused) {
    const auto path = temp_scenario("mismatch.toml", "");
    auto sc = vtvl::sim::load_scenario(path);
    sc.fsw_process = kFswExe;
    std::ofstream(path, std::ios::binary | std::ios::app) << "# changed\n";
    bool refused = false;
    try {
        (void)vtvl::sim::make_flight_computer(sc);
    } catch (const std::runtime_error& e) {
        refused = std::string(e.what()).find("different scenario or vehicle file") != std::string::npos;
    }
    EXPECT_TRUE(refused);
}

// A flight-computer program that does not exist is an error before the run.
TEST(Phase9bSil, MissingProgramIsAnError) {
    auto sc = scenario("guided_landing.toml");
    sc.fsw_process = kSource / "no_such_program";
    bool thrown = false;
    try {
        (void)vtvl::sim::make_flight_computer(sc);
    } catch (const std::runtime_error&) {
        thrown = true;
    }
    EXPECT_TRUE(thrown);
}
