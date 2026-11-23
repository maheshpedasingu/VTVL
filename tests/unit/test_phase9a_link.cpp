// Phase 9a: the message format across the flight-computer boundary and the link
// checks (requirements FSW-01, FM-07, FM-12; decisions P9-01 to P9-04). SOFTWARE tests.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "fsw/command_validation.hpp"
#include "fsw/flight_software.hpp"
#include "interfaces/wire.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"

using vtvl::interfaces::ActuatorCommand;
using vtvl::interfaces::SensorPacket;
namespace wire = vtvl::interfaces::wire;

namespace {

const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

std::uint64_t bits(double v) {
    std::uint64_t b = 0;
    std::memcpy(&b, &v, sizeof v);
    return b;
}

double from_bits(std::uint64_t b) {
    double v = 0.0;
    std::memcpy(&v, &b, sizeof v);
    return v;
}

bool has(const std::vector<std::string>& v, const std::string& needle) {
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

// Rewrites the CRC after a deliberate change, so the test reaches the later checks.
void reseal(std::vector<std::uint8_t>& b) {
    const std::uint32_t c = wire::crc32(b.data(), b.size() - 4);
    for (int i = 0; i < 4; ++i) {
        b[b.size() - 4 + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(c >> (8 * i));
    }
}

SensorPacket odd_packet() {
    SensorPacket p;
    p.tick = -7;
    p.t_s = -0.0;
    p.valid = true;
    p.seq = 0xFFFFFFFFFFFFFFF0ull;
    p.applied_command_seq = 42;
    p.imu.t_meas_s = from_bits(0x7FF8000000ABCDEFull);  // NaN with a payload
    p.imu.dt_s = std::numeric_limits<double>::denorm_min();
    p.imu.delta_v_B = {1.0 / 3.0, -std::numeric_limits<double>::infinity(), 1e308};
    p.imu.delta_theta_B = {std::nextafter(1.0, 2.0), -1e-300, 0.1};
    p.imu.fresh = true;
    p.baro = {1.5, 101325.0, true, false};
    p.altimeter = {2.5, 12.0, false, true};
    p.gnss.t_meas_s = 3.0;
    p.gnss.r_L = {1.0, 2.0, 3.0};
    p.gnss.v_L = {-1.0, -2.0, -3.0};
    p.gnss.fresh = true;
    p.propellant = {4.0, 900.0, true, true};
    p.alignment.q_LB = {0.5, -0.5, 0.5, -0.5};
    p.leg_contact = true;
    p.gimbal_pitch_meas_rad = -0.01;
    p.gimbal_yaw_meas_rad = 0.02;
    p.from_truth = true;
    p.r_L = {7.0, 8.0, 9.0};
    p.q_LB = {0.0, 0.0, 0.0, 1.0};
    p.w_B = {0.1, 0.2, 0.3};
    p.specific_force_B = {9.8, 0.0, -0.0};
    p.propellant_kg = 899.5;
    return p;
}

}  // namespace

// CRC-32 check value of the IEEE polynomial (as zlib): "123456789" -> 0xCBF43926.
TEST(Phase9aLink, Crc32CheckValue) {
    const std::string s = "123456789";
    EXPECT_TRUE(wire::crc32(reinterpret_cast<const std::uint8_t*>(s.data()), s.size()) == 0xCBF43926u);
}

// FM-12: every field arrives bit for bit, including -0.0, a NaN payload, infinity,
// denormals, and re-encoding gives the same bytes.
TEST(Phase9aLink, SensorPacketRoundTripIsBitExact) {
    const SensorPacket p = odd_packet();
    const auto bytes = vtvl::interfaces::encode(p);
    const auto d = vtvl::interfaces::decode_sensor(bytes);
    ASSERT_TRUE(d.ok);
    EXPECT_TRUE(vtvl::interfaces::encode(d.value) == bytes);
    const SensorPacket& q = d.value;
    EXPECT_TRUE(q.tick == -7 && q.seq == p.seq && q.applied_command_seq == 42);
    EXPECT_TRUE(bits(q.t_s) == bits(-0.0));
    EXPECT_TRUE(bits(q.imu.t_meas_s) == 0x7FF8000000ABCDEFull);
    EXPECT_TRUE(bits(q.imu.dt_s) == bits(p.imu.dt_s));
    EXPECT_TRUE(std::isinf(q.imu.delta_v_B.y) && q.imu.delta_v_B.y < 0.0);
    EXPECT_TRUE(bits(q.imu.delta_theta_B.x) == bits(p.imu.delta_theta_B.x));
    EXPECT_TRUE(q.baro.valid && !q.baro.fresh && !q.altimeter.valid && q.altimeter.fresh);
    EXPECT_TRUE(q.alignment.q_LB.x == -0.5 && q.leg_contact && q.from_truth);
    EXPECT_TRUE(bits(q.specific_force_B.z) == bits(-0.0) && q.propellant_kg == 899.5);
}

// The layout is fixed, little-endian, whatever the host: the bytes of a command are
// checked one by one (header, the two sequence numbers, the first double).
TEST(Phase9aLink, CommandLayoutIsFixed) {
    ActuatorCommand c;
    c.seq = 0x0102030405060708ull;
    c.sensor_seq = 9;
    c.throttle = 1.0;  // 0x3FF0000000000000
    c.phase = vtvl::interfaces::FlightPhase::LandingBurn;
    const auto b = vtvl::interfaces::encode(c);
    ASSERT_EQ(b.size(), static_cast<std::size_t>(16 + 8 + 8 + 4 * 8 + 4));
    const std::uint8_t head[] = {0x56, 0x54, 0x56, 0x4C, 1, 0, 2, 0, 52, 0, 0, 0,
                                 8,    7,    6,    5,    4, 3, 2, 1, 9,  0, 0, 0, 0, 0, 0, 0,
                                 0,    0,    0,    0,    0, 0, 0xF0, 0x3F};
    for (std::size_t i = 0; i < sizeof head; ++i) {
        EXPECT_TRUE(b[i] == head[i]);
    }
    EXPECT_TRUE(b[b.size() - 8] == 9);  // phase 9 (LandingBurn) as int32, then the CRC
    const auto d = vtvl::interfaces::decode_command(b);
    ASSERT_TRUE(d.ok);
    EXPECT_TRUE(d.value.seq == c.seq && d.value.sensor_seq == 9 && d.value.throttle == 1.0 &&
                d.value.phase == vtvl::interfaces::FlightPhase::LandingBurn);
}

// Every malformed frame is rejected with a reason; nothing is read past the buffer.
TEST(Phase9aLink, MalformedFramesAreRejected) {
    ActuatorCommand c;
    c.seq = 5;
    const auto good = vtvl::interfaces::encode(c);
    const auto reason = [](std::vector<std::uint8_t> b) { return vtvl::interfaces::decode_command(b).error; };

    auto flipped = good;
    flipped[20] ^= 0x01;  // one bit in the payload
    EXPECT_TRUE(reason(flipped) == "crc mismatch");

    for (std::size_t n = 0; n < good.size(); ++n) {  // every truncation
        EXPECT_FALSE(vtvl::interfaces::decode_command({good.begin(), good.begin() + static_cast<std::ptrdiff_t>(n)}).ok);
    }
    auto magic = good;
    magic[0] = 'X';
    EXPECT_TRUE(reason(magic) == "bad magic");
    auto version = good;
    version[4] = 2;
    EXPECT_TRUE(reason(version) == "unsupported format version");
    EXPECT_TRUE(vtvl::interfaces::decode_sensor(good).error == "unexpected message type");
    auto length = good;
    length[8] = 51;
    EXPECT_TRUE(reason(length) == "payload length does not match the frame");

    auto phase = good;  // phase 99 with a valid CRC
    phase[phase.size() - 8] = 99;
    reseal(phase);
    EXPECT_TRUE(reason(phase) == "unknown flight phase");

    auto longer = good;  // one extra payload byte, length and CRC consistent
    longer.insert(longer.end() - 4, 0);
    longer[8] = 53;
    reseal(longer);
    EXPECT_TRUE(reason(longer) == "payload longer than the message");

    SensorPacket p;
    auto b = vtvl::interfaces::encode(p);
    b[12 + 8 + 8] = 2;  // the `valid` bool set to 2
    reseal(b);
    EXPECT_TRUE(vtvl::interfaces::decode_sensor(b).error == "payload too short or invalid field");
}

// A rejected command is still the actuator side's answer to that command: it keeps
// the command's sequence numbers (with the last valid values).
TEST(Phase9aLink, RejectedCommandKeepsItsSequenceNumbers) {
    vtvl::fsw::CommandValidator v({0.4, 1.0, 0.1, 1.0, 0.01});
    ActuatorCommand c;
    c.seq = 17;
    c.sensor_seq = 33;
    c.throttle = 2.0;  // outside the limits
    const auto r = v.validate(c);
    EXPECT_TRUE(r.rejected && r.command.throttle == 0.0 && r.command.seq == 17 && r.command.sensor_seq == 33);
}

// Commands are numbered from 1 and answer the packet they were computed from; a
// duplicate or out-of-order packet is discarded and the last command repeated.
TEST(Phase9aLink, FlightSoftwareNumbersCommandsAndDiscardsOldPackets) {
    auto sc = scenario("guided_landing.toml");
    vtvl::fsw::FlightSoftware fsw(sc.program, sc.vehicle.navigation, sc.fsw_options());
    SensorPacket p;
    p.seq = 1;
    const auto a = fsw.step(p);
    EXPECT_TRUE(a.command.seq == 1 && a.command.sensor_seq == 1);
    p.seq = 2;
    p.t_s = 0.01;
    const auto b = fsw.step(p);
    EXPECT_TRUE(b.command.seq == 2 && b.command.sensor_seq == 2);
    p.seq = 2;  // duplicate
    const auto c = fsw.step(p);
    EXPECT_TRUE(c.command.seq == 2 && c.command.sensor_seq == 2);
    EXPECT_TRUE(has(c.events, "fault_detected: link_order: sensor packet 2 after 2"));
    p.seq = 1;  // older
    EXPECT_TRUE(has(fsw.step(p).events, "link_order"));
    p.seq = 5;  // two lost (3, 4)
    p.t_s = 0.04;
    const auto e = fsw.step(p);
    EXPECT_TRUE(has(e.events, "fault_detected: link_loss: 2 sensor packets lost before 5"));
    EXPECT_TRUE(e.command.seq == 3 && e.command.sensor_seq == 5);
}

// Command latency is measured from the actuators' report, not inferred: with the
// applied command one behind for three cycles it is declared; up to date, cleared.
TEST(Phase9aLink, CommandLatencyFromTheAppliedSequence) {
    auto sc = scenario("guided_landing.toml");
    vtvl::fsw::FlightSoftware fsw(sc.program, sc.vehicle.navigation, sc.fsw_options());
    SensorPacket p;
    std::vector<std::string> ev;
    for (std::uint64_t k = 1; k <= 6; ++k) {
        p.seq = k;
        p.t_s = 0.01 * static_cast<double>(k);
        p.applied_command_seq = k > 2 ? k - 2 : (k == 2 ? 1 : 0);  // from k = 3 one command behind
        const auto o = fsw.step(p);
        ev.insert(ev.end(), o.events.begin(), o.events.end());
        if (k == 4) {
            EXPECT_FALSE(has(ev, "command_latency"));  // two cycles behind so far
        }
    }
    EXPECT_TRUE(has(ev, "fault_detected: command_latency: actuators 1 command(s) behind"));
    p.seq = 7;
    p.applied_command_seq = 6;  // up to date
    EXPECT_TRUE(has(fsw.step(p).events, "fault_cleared: command_latency"));
}

// End to end (FM-07): late commands are classified as latency, within a few cycles,
// and no longer reported as an actuator fault.
TEST(Phase9aLink, LateCommandsAreClassifiedAsLatency) {
    auto sc = scenario("guided_landing.toml");
    sc.fault.type = vtvl::sim::FaultType::CommandDelay;
    sc.fault.type_name = "command_delay";
    sc.fault.start_s = 0.0;
    sc.fault.magnitude = 0.05;
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    const auto f = vtvl::sim::summarize_faults(sc, r.events);
    EXPECT_TRUE(f.detected && f.classification.rfind("command_latency", 0) == 0);
    EXPECT_LT(f.latency_s(), 0.1);
    EXPECT_FALSE(has_event(r, "fault_detected: actuator"));
    EXPECT_TRUE(f.false_alarms == 0);
}

// Fault-free: no link event of any kind (every packet numbered in order, every command
// applied at once).
TEST(Phase9aLink, NoLinkEventsWithoutAFault) {
    const auto r = vtvl::sim::run_simulation(scenario("guided_landing.toml"), nullptr);
    EXPECT_FALSE(has_event(r, "link_") || has_event(r, "command_latency"));
    EXPECT_TRUE(r.touchdown.within_limits);
}

// Commands 200 ms late: still latency, and the engine and gimbal checks do not mistake the
// delay for a fault, so guidance's engine model is not wrongly rescaled. (Phase 9a held
// the checks; since Phase 9c they compare with the command actually applied.)
TEST(Phase9aLink, ResponseChecksAreHeldWhileCommandsAreLate) {
    auto sc = scenario("guided_landing.toml");
    sc.fault.type = vtvl::sim::FaultType::CommandDelay;
    sc.fault.type_name = "command_delay";
    sc.fault.start_s = 0.0;
    sc.fault.magnitude = 0.2;
    const auto r = vtvl::sim::run_simulation(sc, nullptr);
    EXPECT_TRUE(vtvl::sim::summarize_faults(sc, r.events).classification.rfind("command_latency", 0) == 0);
    EXPECT_FALSE(has_event(r, "engine model scaled"));
    EXPECT_FALSE(has_event(r, "fault_detected: actuator"));
    EXPECT_FALSE(has_event(r, "fault_detected: engine"));
}
