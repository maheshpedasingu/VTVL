// Phase 9c: the remaining fault-management requirements. FM-06 (leg switches that never
// close), FM-09 (bad input never stops the flight software), FM-10 (guidance reports
// limits that hide a model error), FM-11 (fault injection inside the flight software
// only by test command, in test mode), and the monitor comparing the response with the
// command actually applied. Decisions P9-10 to P9-13. SOFTWARE tests.
#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <vector>

#include "sim/executive.hpp"
#include "sim/scenario.hpp"

using vtvl::sim::FaultType;

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;
const std::filesystem::path kFswExe = VTVL_FSW_EXE;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

int count_events(const vtvl::sim::RunResult& r, const std::string& needle) {
    int n = 0;
    for (const auto& e : r.events) {
        n += e.name.find(needle) != std::string::npos ? 1 : 0;
    }
    return n;
}

bool has_event(const vtvl::sim::RunResult& r, const std::string& needle) { return count_events(r, needle) > 0; }

vtvl::sim::Scenario with_fault(const char* name, FaultType type, const char* type_name, double start_s) {
    auto sc = scenario(name);
    sc.fault.type = type;
    sc.fault.type_name = type_name;
    sc.fault.start_s = start_s;
    return sc;
}

}  // namespace

// FM-06: with switches that never close, the monitor detects the arrested descent on the
// ground and guidance cuts the engine off: a landing within limits. Without the monitor
// the engine keeps burning, and the verdict (P7-03 as amended) is not a landing within
// limits.
TEST(Phase9cFaults, FailedOpenSwitchesCutTheEngineOff) {
    auto sc = with_fault("guided_landing.toml", FaultType::LegSwitchOpen, "leg_switch_open", 0.0);
    const auto on = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(on.termination == "landed" && on.touchdown.within_limits);
    EXPECT_TRUE(has_event(on, "fault_detected: leg_switch_failed_open"));
    EXPECT_TRUE(has_event(on, "guidance TerminalDescent -> Landed: descent arrested with the leg switches open"));
    double t_td = -1.0, t_cut = -1.0;
    for (const auto& e : on.events) {
        if (e.name == "touchdown") { t_td = e.t_s; }
        if (e.name == "cutoff_command" && e.t_s > 30.0) { t_cut = e.t_s; }
    }
    EXPECT_GT(t_cut, t_td);
    EXPECT_LT(t_cut - t_td, 0.5);  // within half a second of touchdown
    const auto summary = vtvl::sim::summarize_faults(sc, on.events);
    EXPECT_TRUE(summary.classification.rfind("leg_switch_failed_open", 0) == 0 && summary.false_alarms == 0);

    sc.monitor.enabled = false;
    const auto off = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(off.termination == "landed_engine_running");
    EXPECT_FALSE(off.touchdown.within_limits);
}

// The backup is silent in a nominal landing: the switches close first.
TEST(Phase9cFaults, NominalLandingIsUnchangedByTheBackup) {
    const auto r = vtvl::sim::run_simulation(scenario("guided_landing.toml"), nullptr);
    EXPECT_TRUE(has_event(r, "guidance TerminalDescent -> Landed: leg touchdown switches closed"));
    EXPECT_FALSE(has_event(r, "leg_switch_failed_open") || has_event(r, "descent arrested"));
}

// FM-09: non-finite samples of every sensor, with the monitor on, never stop the flight
// software (with the flight software in its own process for the IMU case).
TEST(Phase9cFaults, NonFiniteInputNeverStopsTheFlightSoftware) {
    for (const char* sensor : {"imu", "baro", "altimeter", "gnss", "propellant"}) {
        auto sc = with_fault("guided_landing.toml", FaultType::SensorNan, "sensor_nan", 20.0);
        sc.fault.sensor = sensor;
        sc.fault.duration_s = std::string(sensor) == "imu" ? 0.2 : 0.0;
        if (std::string(sensor) == "imu") {
            sc.fsw_process = kFswExe;
        }
        const auto r = vtvl::sim::run_simulation(sc, nullptr);
        EXPECT_FALSE(has_event(r, "flight_software_failed")) << sensor;
        EXPECT_TRUE(has_event(r, "fault_detected: numerical")) << sensor;
    }
}

// FM-10: guidance reports when the design-deceleration floor is in use (an engine model
// too weak to decelerate at the design throttle).
TEST(Phase9cFaults, GuidanceReportsTheDecelerationFloor) {
    auto sc = scenario("guided_landing.toml");
    sc.guidance.landing.design_throttle = 0.30;  // below hover: the model gives a_d < 0
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(has_event(r, "guidance_limit: design-deceleration floor (0.2 m/s^2) in use: the engine model gives -"));
    EXPECT_TRUE(count_events(r, "guidance_limit: design-deceleration floor") == 1);  // reported once
}

// FM-10: guidance reports when the lit-coast cosine floor of P8-05 is in use (estimated
// tilt beyond the limit), and when it stops.
TEST(Phase9cFaults, GuidanceReportsTheCosineFloor) {
    auto sc = scenario("guided_landing_wind.toml");
    sc.guidance.landing.max_tilt_rad = 2.0 * 3.14159265358979 / 180.0;
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(has_event(r, "guidance_limit: lit-coast cosine floor (P8-05) in use: estimated tilt"));
    EXPECT_TRUE(has_event(r, "guidance_limit_cleared: lit-coast cosine floor (P8-05)"));
}

// FM-11: a fault inside the flight software is a test command. With test mode off it is
// refused and logged, and has no effect; in test mode it is accepted (and detected),
// identically with the flight software in its own process.
TEST(Phase9cFaults, TestCommandOnlyInTestMode) {
    auto sc = with_fault("guided_landing.toml", FaultType::NavCorruption, "nav_corruption", 25.0);
    sc.fault.vector = {10.0, 0.0, 10.0};
    const auto off = vtvl::sim::run_simulation(sc, nullptr);
#ifdef VTVL_FLIGHT_BUILD
    EXPECT_TRUE(has_event(off, "test_command_refused: flight build"));
#else
    EXPECT_TRUE(has_event(off, "test_command_refused: test mode is off"));
#endif
    EXPECT_FALSE(has_event(off, "fault_injection") || has_event(off, "fault_detected"));
    EXPECT_TRUE(off.touchdown.within_limits);

    sc.fsw_test_mode = true;
    const auto on = vtvl::sim::run_simulation(sc, nullptr);
#ifndef VTVL_FLIGHT_BUILD
    EXPECT_TRUE(has_event(on, "fault_injection: navigation estimate corrupted (test command)"));
    EXPECT_TRUE(vtvl::sim::summarize_faults(sc, on.events).classification.rfind("estimator_divergence", 0) == 0);
    EXPECT_TRUE(on.touchdown.within_limits);
#endif
}

// FM-11 through the process: the same events in SIL. The scenario is a file here, since
// the flight-software program reads its configuration from the file (P9-06).
TEST(Phase9cFaults, TestCommandInSilMatchesInProcess) {
    auto sc = scenario("guided_landing_nav_test.toml");
    ASSERT_TRUE(sc.fsw_test_mode && sc.fault.type == FaultType::NavCorruption);
    const auto a = vtvl::sim::run_simulation(sc, nullptr);
    sc.fsw_process = kFswExe;
    const auto b = vtvl::sim::run_simulation(sc, nullptr);
    ASSERT_EQ(a.events.size(), b.events.size());
    for (std::size_t i = 0; i < a.events.size(); ++i) {
        EXPECT_TRUE(a.events[i].name == b.events[i].name && a.events[i].t_s == b.events[i].t_s);
    }
#ifndef VTVL_FLIGHT_BUILD
    EXPECT_TRUE(has_event(b, "fault_injection: navigation estimate corrupted (test command)"));
#endif
}

// P9-04 alternative: with commands 200 ms late, the engine and gimbal checks compare the
// response with the command the actuators applied (from their report), so the delay is
// not mistaken for an engine or gimbal fault although the checks keep running.
TEST(Phase9cFaults, ChecksUseTheAppliedCommand) {
    auto sc = with_fault("guided_landing.toml", FaultType::CommandDelay, "command_delay", 0.0);
    sc.fault.magnitude = 0.2;
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(has_event(r, "fault_detected: command_latency"));
    EXPECT_FALSE(has_event(r, "fault_detected: engine") || has_event(r, "fault_detected: actuator"));
}
