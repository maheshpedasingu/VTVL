// Phase 8c: fault injection, detection and response (directive section 15; model M-18;
// decisions P8-07 to P8-10). Unit tests of each monitor check and each response, the
// [fault] configuration, and end-to-end runs. SOFTWARE tests: they show the monitor
// and the responses do what M-18 says on this model.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "core/quaternion.hpp"
#include "fsw/fault_monitor.hpp"
#include "fsw/guidance.hpp"
#include "fsw/navigation.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "sim/toml_subset.hpp"

using vtvl::core::Vec3;
using vtvl::fsw::FaultMonitor;
using vtvl::fsw::FaultMonitorConfig;
using vtvl::fsw::MonitorAction;
using vtvl::fsw::MonitorInputs;
using vtvl::interfaces::NisRecord;
using vtvl::interfaces::SensorPacket;
using vtvl::sim::FaultType;

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

FaultMonitorConfig monitor_config() {
    FaultMonitorConfig c = scenario("guided_landing.toml").monitor;
    c.enabled = true;
    return c;
}

bool contains(const std::vector<std::string>& v, const std::string& needle) {
    for (const auto& s : v) {
        if (s.find(needle) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool has_event(const vtvl::sim::RunResult& r, const std::string& needle) {
    for (const auto& e : r.events) {
        if (e.name.find(needle) != std::string::npos) {
            return true;
        }
    }
    return false;
}

SensorPacket packet_at(double t) {
    SensorPacket p;
    p.t_s = t;
    p.valid = true;
    p.imu.fresh = true;
    p.imu.t_meas_s = t;
    p.imu.dt_s = 0.01;
    return p;
}

// Writes a copy of a shipped scenario with extra text appended; returns its path.
std::filesystem::path scenario_with(const char* name, const std::string& extra) {
    std::string text;
    {
        std::ifstream in(kSource / "config" / "scenarios" / name);
        std::stringstream ss;
        ss << in.rdbuf();
        text = ss.str();
    }
    const std::string from = "\"../vehicles/h1.toml\"";
    text.replace(text.find(from), from.size(), "\"" + (kSource / "config" / "vehicles" / "h1.toml").generic_string() + "\"");
    const auto path = std::filesystem::temp_directory_path() / "vtvl_fault_test.toml";
    std::ofstream out(path);
    out << text << "\n" << extra << "\n";
    return path;
}

bool load_fails_mentioning(const std::string& extra, const std::string& needle) {
    try {
        (void)vtvl::sim::load_scenario(scenario_with("guided_landing.toml", extra));
    } catch (const vtvl::sim::ConfigError& e) {
        return std::string(e.what()).find(needle) != std::string::npos;
    }
    return false;
}

}  // namespace

// [fault] parsing: types, required keys, ranges; [fault_monitor] default on.
TEST(Phase8cFaults, FaultTableIsParsedAndChecked) {
    const auto sc = vtvl::sim::load_scenario(scenario_with(
        "guided_landing.toml", "[fault]\ntype = \"sensor_bias\"\nsensor = \"gnss\"\nstart_s = 25.0\nduration_s = 2.0\n"
                               "vector = [20.0, 0.0, -1.0]"));
    EXPECT_TRUE(sc.fault.type == FaultType::SensorBias);
    EXPECT_TRUE(sc.fault.sensor == "gnss");
    EXPECT_NEAR(sc.fault.vector.z, -1.0, 0.0);
    EXPECT_TRUE(!sc.fault.active(24.999) && sc.fault.active(25.0) && sc.fault.active(26.9) && !sc.fault.active(27.0));
    EXPECT_TRUE(sc.monitor.enabled);  // on by default for guided hops
    EXPECT_FALSE(scenario("guided_landing.toml").fault.type != FaultType::None);
    EXPECT_TRUE(load_fails_mentioning("[fault]\ntype = \"gremlins\"\nstart_s = 1.0", "fault.type"));
    EXPECT_TRUE(load_fails_mentioning("[fault]\ntype = \"sensor_dropout\"\nsensor = \"lidar\"\nstart_s = 1.0",
                                      "fault.sensor"));
    EXPECT_TRUE(load_fails_mentioning("[fault]\ntype = \"engine_underperformance\"\nstart_s = 1.0\nmagnitude = 1.5",
                                      "fault.magnitude"));
    EXPECT_TRUE(load_fails_mentioning("[fault]\ntype = \"gimbal_stuck\"\nstart_s = 1.0", "fault.axis"));
    EXPECT_TRUE(load_fails_mentioning("[fault]\ntype = \"packet_loss\"\nstart_s = 1.0\ncolour = 3.0", "fault.colour"));
}

// Numerical screening: a non-finite sample is replaced by the last good one, marked
// not fresh, reported once, and cleared when samples are finite again.
TEST(Phase8cFaults, NonFiniteSamplesAreDiscarded) {
    FaultMonitor m(monitor_config());
    std::vector<std::string> ev;
    SensorPacket good = packet_at(1.0);
    good.imu.delta_v_B = {0.098, 0.0, 0.0};
    m.screen_packet(good, ev);
    SensorPacket bad = packet_at(1.01);
    bad.imu.delta_v_B.x = std::numeric_limits<double>::quiet_NaN();
    m.screen_packet(bad, ev);
    EXPECT_FALSE(bad.imu.fresh);
    EXPECT_NEAR(bad.imu.delta_v_B.x, 0.098, 0.0);
    EXPECT_TRUE(contains(ev, "fault_detected: numerical: imu"));
    const auto n = ev.size();
    SensorPacket bad2 = packet_at(1.02);
    bad2.imu.delta_v_B.y = std::numeric_limits<double>::infinity();
    m.screen_packet(bad2, ev);
    EXPECT_TRUE(ev.size() == n);  // reported once per episode
    SensorPacket ok = packet_at(1.03);
    m.screen_packet(ok, ev);
    EXPECT_TRUE(ok.imu.fresh);
    EXPECT_TRUE(contains(ev, "fault_cleared: numerical: imu"));
}

// Dropout: no fresh sample for 3 periods + one FSW period; cleared on resumption.
TEST(Phase8cFaults, DropoutIsDeclaredAfterThreePeriods) {
    FaultMonitorConfig c = monitor_config();
    FaultMonitor m(c);
    std::vector<std::string> ev;
    SensorPacket p = packet_at(0.0);
    p.gnss.fresh = true;
    m.screen_packet(p, ev);
    double t = 0.0;
    while (!contains(ev, "dropout: no gnss")) {
        t += 0.01;
        SensorPacket q = packet_at(t);
        m.screen_packet(q, ev);
        ASSERT_TRUE(t < 2.0);
    }
    EXPECT_NEAR(t, 3.0 * c.gnss_period_s + c.fsw_period_s, 0.011);
    SensorPacket back = packet_at(t + 0.01);
    back.gnss.fresh = true;
    m.screen_packet(back, ev);
    EXPECT_TRUE(contains(ev, "fault_cleared: dropout: gnss"));
}

// Consistency: a GNSS position step (velocity still consistent, barometer accepting)
// isolates GNSS; GNSS velocity inconsistent means the estimate diverged (reset); a
// barometer streak alone does not isolate it unless GNSS agreed since it began.
TEST(Phase8cFaults, ConsistencyChecksTellASensorFaultFromADivergence) {
    const auto gnss = [](bool acc, double nis_v) {
        NisRecord r;
        r.sensor = "gnss";
        r.accepted = acc;
        r.nis = acc ? 3.0 : 100.0;
        r.nis_velocity = nis_v;
        return r;
    };
    const auto baro = [](bool acc) {
        NisRecord r;
        r.sensor = "baro";
        r.accepted = acc;
        return r;
    };
    {
        FaultMonitor m(monitor_config());
        std::vector<std::string> ev;
        MonitorAction a = MonitorAction::None;
        for (int k = 0; k < 3; ++k) {
            a = m.check_consistency({gnss(false, 2.0), baro(true)}, 30.0 + 0.2 * k, ev);
        }
        EXPECT_TRUE(a == MonitorAction::IsolateGnss);
        EXPECT_TRUE(contains(ev, "sensor_inconsistent: gnss"));
    }
    {
        FaultMonitor m(monitor_config());
        std::vector<std::string> ev;
        MonitorAction a = MonitorAction::None;
        for (int k = 0; k < 3; ++k) {
            a = m.check_consistency({gnss(false, k == 1 ? 50.0 : 2.0), baro(true)}, 30.0 + 0.2 * k, ev);
        }
        EXPECT_TRUE(a == MonitorAction::ResetNavToGnss);  // velocity failed once in the streak
        EXPECT_TRUE(contains(ev, "estimator_divergence"));
    }
    {
        FaultMonitor m(monitor_config());
        std::vector<std::string> ev;
        MonitorAction a = MonitorAction::None;
        // A corrupted estimate: the barometer (20 Hz) rejects first; GNSS accepted just
        // BEFORE the corruption but not since, so the barometer is NOT blamed; then GNSS
        // rejects too.
        (void)m.check_consistency({gnss(true, 1.0), baro(true)}, 29.9, ev);
        for (int k = 0; k < 15 && a == MonitorAction::None; ++k) {
            std::vector<NisRecord> n{baro(false)};
            if (k % 4 == 3) {
                n.push_back(gnss(false, 2.0));
            }
            a = m.check_consistency(n, 30.0 + 0.05 * k, ev);
        }
        EXPECT_TRUE(a == MonitorAction::ResetNavToGnss);
        EXPECT_FALSE(contains(ev, "barometer rejected 5"));
    }
}

// Engine: the thrust estimate against the replica. A 20 % weak engine is declared
// after the settle and persistence times; the nominal engine is not.
TEST(Phase8cFaults, EngineUnderperformanceIsDetectedFromTheThrustEstimate) {
    const FaultMonitorConfig c = monitor_config();
    const double thrust_full = c.mass_flow_max_kg_s * c.isp_vacuum_s * 9.80665;
    for (const double k : {1.0, 0.8}) {
        FaultMonitor m(c);
        std::vector<std::string> ev;
        double t_detect = -1.0;
        for (int i = 0; i <= 600; ++i) {
            MonitorInputs in;
            in.t_s = 0.01 * i;
            in.airborne = true;
            in.nav_valid = true;
            in.have_specific_force = true;
            in.q_LB = vtvl::fsw::fsw_upright_attitude();
            in.altitude_m = 100000.0;  // vacuum: no pressure thrust, no drag
            in.mass_kg = 3000.0;
            in.throttle_cmd = 0.8;
            // True specific force: the engine at its true thrust, with the replica's lag.
            const double eta = in.t_s < c.ignition_delay_s ? 0.0 : 0.8;
            in.specific_force_x = k * eta * thrust_full / in.mass_kg;
            if (m.check_engine(in, ev) == MonitorAction::ScaleThrust && t_detect < 0.0) {
                t_detect = in.t_s;
            }
        }
        if (k == 1.0) {
            EXPECT_TRUE(t_detect < 0.0);
        } else {
            EXPECT_GT(t_detect, c.ignition_delay_s + c.engine_settle_s);
            EXPECT_NEAR(m.thrust_ratio(), 0.8, 0.01);
            EXPECT_TRUE(contains(ev, "engine_underperformance"));
        }
    }
}

// Gimbal: a readback that follows the actuator model raises nothing; a frozen one
// is declared stuck.
TEST(Phase8cFaults, GimbalReadbackAgainstTheActuatorModel) {
    const FaultMonitorConfig c = monitor_config();
    for (const bool stuck : {false, true}) {
        FaultMonitor m(c);
        std::vector<std::string> ev;
        double actual = 0.0;
        double cmd_prev = 0.0;
        bool declared = false;
        for (int i = 0; i < 200; ++i) {
            const double t = 0.01 * i;
            const double cmd = 0.05 * std::sin(2.0 * t);
            if (!stuck || t < 0.5) {
                // Exact actuator over one cycle at 1 ms (the truth integrates the same law).
                for (int j = 0; j < 10; ++j) {
                    const double r = std::clamp((cmd_prev - actual) / c.gimbal_time_constant_s,
                                                -c.gimbal_rate_limit_rad_s, c.gimbal_rate_limit_rad_s);
                    actual += r * 1e-3;
                }
            }
            SensorPacket p = packet_at(t);
            p.gimbal_pitch_meas_rad = actual;
            MonitorInputs in;
            in.gimbal_pitch_cmd_prev = cmd_prev;
            declared = declared || m.check_gimbal(p, in, ev) == MonitorAction::GimbalFault;
            cmd_prev = cmd;
        }
        EXPECT_TRUE(declared == stuck);
        if (stuck) {
            EXPECT_TRUE(contains(ev, "actuator_stuck: gimbal pitch"));
        }
    }
}

// Leg switches: closed with the feet far above the ground is implausible.
TEST(Phase8cFaults, LegSwitchClosedHighUpIsImplausible) {
    FaultMonitor m(monitor_config());
    std::vector<std::string> ev;
    MonitorInputs in;
    in.nav_valid = true;
    in.foot_height_m = 0.3;
    EXPECT_FALSE(m.check_leg_switch(true, in, ev));  // plausible: near the ground
    in.foot_height_m = 250.0;
    EXPECT_TRUE(m.check_leg_switch(true, in, ev));
    EXPECT_TRUE(contains(ev, "leg_switch_implausible"));
}

// Guidance response: the engine model scales, and the landing re-plans its design
// throttle so the design deceleration is kept (capped at 90 % throttle).
TEST(Phase8cFaults, ThrustScaleReplansTheLanding) {
    const auto sc = scenario("guided_landing.toml");
    vtvl::fsw::HopGuidance g(sc.guidance);
    const double a0 = g.design_deceleration(2900.0);
    g.set_thrust_scale(0.85);
    EXPECT_NEAR(g.thrust_scale(), 0.85, 1e-12);
    EXPECT_NEAR(g.design_deceleration(2900.0), a0, 1e-9);  // 0.70 / 0.85 = 0.82 < 0.9
    g.set_thrust_scale(0.6);
    EXPECT_LT(g.design_deceleration(2900.0), a0);           // capped at 0.9: less, but positive
    EXPECT_GE(g.design_deceleration(2900.0), 0.2);
}

// Navigation responses: isolation stops a sensor's updates; a reset puts the
// estimate on the fix; a gap is bridged with the last sample.
TEST(Phase8cFaults, NavigationResponses) {
    const auto sc = scenario("guided_landing.toml");
    vtvl::fsw::Navigator nav(sc.vehicle.navigation);
    SensorPacket p;
    p.alignment.fresh = true;
    p.alignment.q_LB = vtvl::fsw::fsw_upright_attitude();
    nav.step(p);
    ASSERT_TRUE(nav.initialised());
    nav.reset_position_velocity({10.0, 20.0, 30.0}, {1.0, 2.0, 3.0}, 1.5, 3.0, 0.1);
    EXPECT_NEAR(nav.state().r_L.y, 20.0, 0.0);
    EXPECT_NEAR(nav.state().v_L.z, 3.0, 0.0);
    EXPECT_NEAR(std::sqrt(nav.covariance()(2, 2)), 3.0, 1e-12);
    EXPECT_NEAR(nav.covariance()(0, 3), 0.0, 0.0);
    nav.isolate(vtvl::fsw::Navigator::Sensor::Gnss);
    nav.set_bridge_imu_gaps(true);
    // Free fall in vacuum-like conditions: dv = 0 (specific force 0), two samples
    // 0.1 s apart: the 0.09 s gap is bridged with the last sample.
    const auto imu = [](double t) {
        SensorPacket q;
        q.imu.fresh = true;
        q.imu.t_meas_s = t;
        q.imu.dt_s = 0.01;
        return q;
    };
    SensorPacket a = imu(0.01);
    nav.step(a);
    SensorPacket b = imu(0.11);
    b.gnss.fresh = true;
    b.gnss.t_meas_s = 0.11;
    b.gnss.r_L = {1000.0, 0.0, 0.0};
    nav.step(b);
    EXPECT_NEAR(nav.last_gap_s(), 0.09, 1e-12);
    EXPECT_NEAR(nav.time(), 0.11, 1e-12);
    EXPECT_TRUE(nav.telemetry().nis.empty());  // isolated: the GNSS fix was not used
}

// End to end: without a fault, the monitor changes nothing (bit-identical flight).
TEST(Phase8cFaults, MonitorIsTransparentWithoutAFault) {
    auto on = scenario("guided_landing.toml");
    auto off = on;
    off.monitor.enabled = false;
    const auto a = vtvl::sim::run_simulation(on, nullptr);
    const auto b = vtvl::sim::run_simulation(off, nullptr);
    EXPECT_TRUE(a.final_state.r_L.x == b.final_state.r_L.x && a.final_state.r_L.y == b.final_state.r_L.y);
    EXPECT_TRUE(a.t_end_s == b.t_end_s);
    EXPECT_FALSE(has_event(a, "fault_"));
    EXPECT_TRUE(vtvl::sim::summarize_faults(on.fault, a.events).false_alarms == 0);
}

// End to end: a spurious leg switch in flight cuts the engine without the monitor;
// with it, the switch is ignored and the vehicle lands (descent arrested).
TEST(Phase8cFaults, SpuriousLegSwitchEndToEnd) {
    auto sc = scenario("guided_landing.toml");
    sc.fault.type = FaultType::LegSwitchSpurious;
    sc.fault.type_name = "leg_switch_spurious";
    sc.fault.start_s = 30.0;
    const auto with = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(with.termination == "landed" && with.touchdown.within_limits);
    EXPECT_TRUE(has_event(with, "descent arrested"));
    const auto f = vtvl::sim::summarize_faults(sc.fault, with.events);
    EXPECT_TRUE(f.detected && f.classification.rfind("leg_switch_implausible", 0) == 0);
    EXPECT_NEAR(f.latency_s(), 0.0, 0.011);
    sc.monitor.enabled = false;
    const auto without = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_FALSE(without.touchdown.within_limits);
}

// End to end: a NaN IMU sample without the monitor crashes the flight software (an
// exception), which the executive records; the run goes on with the last command.
TEST(Phase8cFaults, FlightSoftwareExceptionIsRecordedAsAFailure) {
    auto sc = scenario("guided_landing.toml");
    sc.fault.type = FaultType::SensorNan;
    sc.fault.type_name = "sensor_nan";
    sc.fault.sensor = "imu";
    sc.fault.start_s = 25.0;
    sc.fault.duration_s = 0.2;
    sc.monitor.enabled = false;
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(has_event(r, "flight_software_failed") || !r.touchdown.within_limits);
    sc.monitor.enabled = true;
    const auto m = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(m.touchdown.within_limits);
    EXPECT_FALSE(has_event(m, "flight_software_failed"));
}

// End to end: lost packets. The flight computer does not run (no command changes in
// the gap); the IMU gap is reported and bridged when packets return.
TEST(Phase8cFaults, PacketLossIsBridged) {
    auto sc = scenario("guided_landing.toml");
    sc.fault.type = FaultType::PacketLoss;
    sc.fault.type_name = "packet_loss";
    sc.fault.start_s = 25.0;
    sc.fault.duration_s = 1.0;
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    for (const auto& e : r.events) {
        EXPECT_FALSE(e.t_s > 25.0 + 1e-9 && e.t_s < 26.0 - 1e-9 && e.name.rfind("guidance", 0) == 0);
    }
    EXPECT_TRUE(has_event(r, "fault_detected: link_loss: 100 sensor packets lost"));  // Phase 9a (FM-07)
    EXPECT_FALSE(has_event(r, "fault_detected: data_gap"));  // explained by the link check
    EXPECT_TRUE(has_event(r, "bridged"));
    EXPECT_TRUE(r.touchdown.within_limits);
}

// The fault record: latency from the injection, false alarms before it.
TEST(Phase8cFaults, FaultSummary) {
    vtvl::sim::FaultSpec f;
    f.type = FaultType::SensorDropout;
    f.type_name = "sensor_dropout";
    f.start_s = 10.0;
    const std::vector<vtvl::sim::SimEvent> ev{{"fault_detected: dropout: early", 5.0},
                                               {"fault_injected: sensor_dropout gnss", 10.0},
                                               {"fault_detected: dropout: no gnss sample", 10.52},
                                               {"fault_response: something", 10.52}};
    const auto s = vtvl::sim::summarize_faults(f, ev);
    EXPECT_TRUE(s.detected && s.false_alarms == 1);
    EXPECT_NEAR(s.latency_s(), 0.52, 1e-12);
    EXPECT_TRUE(s.classification == "dropout: no gnss sample");
    EXPECT_TRUE(s.responses.size() == 1);
}

// Decision review 2026-11-22: an engine detection with no injected fault is correct when
// the TRUE engine is dispersed below the monitor threshold, and is not a false alarm.
TEST(Phase8cFaults, DispersedEngineDetectionIsNotAFalseAlarm) {
    const vtvl::sim::FaultSpec none{};
    const std::vector<vtvl::sim::SimEvent> ev{{"fault_detected: engine_underperformance: thrust 0.900", 12.0},
                                               {"fault_detected: dropout: no gnss sample", 20.0}};
    const auto weak = vtvl::sim::summarize_faults(none, ev, 0.90, 0.92);
    EXPECT_TRUE(weak.dispersion_detections == 1);
    EXPECT_TRUE(weak.false_alarms == 1);  // the dropout is still a false alarm
    const auto nominal = vtvl::sim::summarize_faults(none, ev, 1.0, 0.92);
    EXPECT_TRUE(nominal.dispersion_detections == 0);
    EXPECT_TRUE(nominal.false_alarms == 2);
}
