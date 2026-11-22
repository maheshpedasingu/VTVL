// wire.hpp - the byte format of the messages that cross the flight-computer
// boundary (Phase 9a; requirements FSW-01, FM-07, FM-12).
//
// Every message is one frame:
//
//   offset  size  field
//   0       4     magic "VTVL" (bytes 0x56 0x54 0x56 0x4C)
//   4       2     format version (kWireVersion)
//   6       2     message type (MessageType)
//   8       4     payload length n [bytes]
//   12      n     payload: the fields of the struct, in declaration order
//   12+n    4     CRC-32 (IEEE 802.3, as zlib) of bytes 0 .. 12+n-1
//
// All integers are little-endian whatever the host. A double is its IEEE-754 bit
// pattern as a little-endian 64-bit integer, so every value, including -0.0, NaN
// payloads and infinities, arrives bit for bit: a run through the wire format is
// identical to a run without it (FM-12). bool is one byte, 0 or 1. Enums are 32-bit
// signed integers.
//
// decode_* never throws and never reads past the buffer: a frame with a wrong magic,
// version, type, length or CRC, or a bool other than 0/1, is rejected with a reason.
//
// Header-only and dependent only on interfaces/packets.hpp and the standard
// library, so the flight software may include it (V-14).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "interfaces/packets.hpp"

namespace vtvl::interfaces {

inline constexpr std::uint16_t kWireVersion = 1;
inline constexpr std::uint32_t kWireMagic = 0x4C565456u;  // "VTVL" read as little-endian
inline constexpr std::size_t kFrameOverhead = 16;         // header 12 + CRC 4

enum class MessageType : std::uint16_t { Sensor = 1, Command = 2 };

namespace wire {

// CRC-32, reflected polynomial 0xEDB88320, initial value and final XOR 0xFFFFFFFF.
[[nodiscard]] constexpr std::array<std::uint32_t, 256> make_crc_table() {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint32_t c = i;
        for (int k = 0; k < 8; ++k) {
            c = (c & 1u) != 0u ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        }
        table[i] = c;
    }
    return table;
}
inline constexpr std::array<std::uint32_t, 256> kCrcTable = make_crc_table();

[[nodiscard]] inline std::uint32_t crc32(const std::uint8_t* data, std::size_t n) {
    std::uint32_t c = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < n; ++i) {
        c = kCrcTable[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    }
    return c ^ 0xFFFFFFFFu;
}

class Writer {
public:
    void u8(std::uint8_t v) { bytes_.push_back(v); }
    void u16(std::uint16_t v) { put(v, 2); }
    void u32(std::uint32_t v) { put(v, 4); }
    void u64(std::uint64_t v) { put(v, 8); }
    void i32(std::int32_t v) { put(static_cast<std::uint32_t>(v), 4); }
    void i64(std::int64_t v) { put(static_cast<std::uint64_t>(v), 8); }
    void f64(double v) {
        std::uint64_t bits = 0;
        static_assert(sizeof bits == sizeof v);
        std::memcpy(&bits, &v, sizeof v);
        put(bits, 8);
    }
    void boolean(bool v) { u8(v ? 1 : 0); }
    void vec3(const core::Vec3& v) {
        f64(v.x);
        f64(v.y);
        f64(v.z);
    }
    void quat(const core::Quaternion& q) {
        f64(q.w);
        f64(q.x);
        f64(q.y);
        f64(q.z);
    }
    [[nodiscard]] std::vector<std::uint8_t>& bytes() { return bytes_; }

private:
    void put(std::uint64_t v, int n) {
        for (int i = 0; i < n; ++i) {
            bytes_.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
        }
    }
    std::vector<std::uint8_t> bytes_;
};

// Reads from a bounded buffer; any read past the end, or an invalid bool, sets
// failed() and returns zero, so a decoder can read everything and check once.
class Reader {
public:
    Reader(const std::uint8_t* data, std::size_t n) : data_(data), n_(n) {}
    std::uint8_t u8() { return static_cast<std::uint8_t>(get(1)); }
    std::uint16_t u16() { return static_cast<std::uint16_t>(get(2)); }
    std::uint32_t u32() { return static_cast<std::uint32_t>(get(4)); }
    std::uint64_t u64() { return get(8); }
    std::int32_t i32() { return static_cast<std::int32_t>(static_cast<std::uint32_t>(get(4))); }
    std::int64_t i64() { return static_cast<std::int64_t>(get(8)); }
    double f64() {
        const std::uint64_t bits = get(8);
        double v = 0.0;
        std::memcpy(&v, &bits, sizeof v);
        return v;
    }
    bool boolean() {
        const std::uint8_t b = u8();
        if (b > 1) {
            failed_ = true;
        }
        return b == 1;
    }
    core::Vec3 vec3() {
        core::Vec3 v;
        v.x = f64();
        v.y = f64();
        v.z = f64();
        return v;
    }
    core::Quaternion quat() {
        core::Quaternion q;
        q.w = f64();
        q.x = f64();
        q.y = f64();
        q.z = f64();
        return q;
    }
    [[nodiscard]] bool failed() const { return failed_; }
    [[nodiscard]] std::size_t remaining() const { return failed_ ? 0 : n_ - pos_; }

private:
    std::uint64_t get(std::size_t n) {
        if (failed_ || n > n_ - pos_) {
            failed_ = true;
            return 0;
        }
        std::uint64_t v = 0;
        for (std::size_t i = 0; i < n; ++i) {
            v |= static_cast<std::uint64_t>(data_[pos_ + i]) << (8 * i);
        }
        pos_ += n;
        return v;
    }
    const std::uint8_t* data_;
    std::size_t n_;
    std::size_t pos_{0};
    bool failed_{false};
};

inline void write_scalar(Writer& w, const ScalarSample& s) {
    w.f64(s.t_meas_s);
    w.f64(s.value);
    w.boolean(s.valid);
    w.boolean(s.fresh);
}
inline ScalarSample read_scalar(Reader& r) {
    ScalarSample s;
    s.t_meas_s = r.f64();
    s.value = r.f64();
    s.valid = r.boolean();
    s.fresh = r.boolean();
    return s;
}

inline void write_payload(Writer& w, const SensorPacket& p) {
    w.i64(p.tick);
    w.f64(p.t_s);
    w.boolean(p.valid);
    w.u64(p.seq);
    w.u64(p.applied_command_seq);
    w.f64(p.imu.t_meas_s);
    w.f64(p.imu.dt_s);
    w.vec3(p.imu.delta_v_B);
    w.vec3(p.imu.delta_theta_B);
    w.boolean(p.imu.fresh);
    write_scalar(w, p.baro);
    write_scalar(w, p.altimeter);
    w.f64(p.gnss.t_meas_s);
    w.vec3(p.gnss.r_L);
    w.vec3(p.gnss.v_L);
    w.boolean(p.gnss.fresh);
    write_scalar(w, p.propellant);
    w.f64(p.alignment.t_meas_s);
    w.vec3(p.alignment.r_L);
    w.vec3(p.alignment.v_L);
    w.quat(p.alignment.q_LB);
    w.boolean(p.alignment.fresh);
    w.boolean(p.leg_contact);
    w.f64(p.gimbal_pitch_meas_rad);
    w.f64(p.gimbal_yaw_meas_rad);
    w.boolean(p.from_truth);
    w.vec3(p.r_L);
    w.vec3(p.v_L);
    w.quat(p.q_LB);
    w.vec3(p.w_B);
    w.vec3(p.specific_force_B);
    w.f64(p.propellant_kg);
}
inline SensorPacket read_sensor(Reader& r) {
    SensorPacket p;
    p.tick = r.i64();
    p.t_s = r.f64();
    p.valid = r.boolean();
    p.seq = r.u64();
    p.applied_command_seq = r.u64();
    p.imu.t_meas_s = r.f64();
    p.imu.dt_s = r.f64();
    p.imu.delta_v_B = r.vec3();
    p.imu.delta_theta_B = r.vec3();
    p.imu.fresh = r.boolean();
    p.baro = read_scalar(r);
    p.altimeter = read_scalar(r);
    p.gnss.t_meas_s = r.f64();
    p.gnss.r_L = r.vec3();
    p.gnss.v_L = r.vec3();
    p.gnss.fresh = r.boolean();
    p.propellant = read_scalar(r);
    p.alignment.t_meas_s = r.f64();
    p.alignment.r_L = r.vec3();
    p.alignment.v_L = r.vec3();
    p.alignment.q_LB = r.quat();
    p.alignment.fresh = r.boolean();
    p.leg_contact = r.boolean();
    p.gimbal_pitch_meas_rad = r.f64();
    p.gimbal_yaw_meas_rad = r.f64();
    p.from_truth = r.boolean();
    p.r_L = r.vec3();
    p.v_L = r.vec3();
    p.q_LB = r.quat();
    p.w_B = r.vec3();
    p.specific_force_B = r.vec3();
    p.propellant_kg = r.f64();
    return p;
}

inline void write_payload(Writer& w, const ActuatorCommand& c) {
    w.u64(c.seq);
    w.u64(c.sensor_seq);
    w.f64(c.throttle);
    w.f64(c.gimbal_pitch_rad);
    w.f64(c.gimbal_yaw_rad);
    w.f64(c.rcs_roll_on_time_s);
    w.i32(static_cast<std::int32_t>(c.phase));
}
inline ActuatorCommand read_command(Reader& r) {
    ActuatorCommand c;
    c.seq = r.u64();
    c.sensor_seq = r.u64();
    c.throttle = r.f64();
    c.gimbal_pitch_rad = r.f64();
    c.gimbal_yaw_rad = r.f64();
    c.rcs_roll_on_time_s = r.f64();
    c.phase = static_cast<FlightPhase>(r.i32());
    return c;
}

template <class T>
[[nodiscard]] std::vector<std::uint8_t> frame(MessageType type, const T& message) {
    Writer w;
    w.u32(kWireMagic);
    w.u16(kWireVersion);
    w.u16(static_cast<std::uint16_t>(type));
    w.u32(0);  // payload length, patched below
    write_payload(w, message);
    auto& b = w.bytes();
    const auto n = static_cast<std::uint32_t>(b.size() - 12);
    for (int i = 0; i < 4; ++i) {
        b[8 + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(n >> (8 * i));
    }
    w.u32(crc32(b.data(), b.size()));
    return std::move(b);
}

// Checks the frame and returns a reader positioned at the payload, or an error.
[[nodiscard]] inline std::string open_frame(const std::vector<std::uint8_t>& bytes, MessageType type,
                                            std::size_t& payload_size) {
    if (bytes.size() < kFrameOverhead) {
        return "frame shorter than its header";
    }
    Reader h(bytes.data(), 12);
    if (h.u32() != kWireMagic) {
        return "bad magic";
    }
    if (h.u16() != kWireVersion) {
        return "unsupported format version";
    }
    if (h.u16() != static_cast<std::uint16_t>(type)) {
        return "unexpected message type";
    }
    payload_size = h.u32();
    if (payload_size != bytes.size() - kFrameOverhead) {
        return "payload length does not match the frame";
    }
    Reader c(bytes.data() + 12 + payload_size, 4);
    if (c.u32() != crc32(bytes.data(), 12 + payload_size)) {
        return "crc mismatch";
    }
    return {};
}

}  // namespace wire

template <class T>
struct Decoded {
    bool ok{false};
    std::string error;
    T value{};
};

[[nodiscard]] inline std::vector<std::uint8_t> encode(const SensorPacket& p) {
    return wire::frame(MessageType::Sensor, p);
}
[[nodiscard]] inline std::vector<std::uint8_t> encode(const ActuatorCommand& c) {
    return wire::frame(MessageType::Command, c);
}

namespace wire {
template <class T, class ReadFn>
[[nodiscard]] Decoded<T> decode_as(const std::vector<std::uint8_t>& bytes, MessageType type, ReadFn read) {
    Decoded<T> d;
    std::size_t n = 0;
    d.error = open_frame(bytes, type, n);
    if (!d.error.empty()) {
        return d;
    }
    Reader r(bytes.data() + 12, n);
    d.value = read(r);
    if (r.failed()) {
        d.error = "payload too short or invalid field";
        return d;
    }
    if (r.remaining() != 0) {
        d.error = "payload longer than the message";
        return d;
    }
    d.ok = true;
    return d;
}
}  // namespace wire

[[nodiscard]] inline Decoded<SensorPacket> decode_sensor(const std::vector<std::uint8_t>& bytes) {
    return wire::decode_as<SensorPacket>(bytes, MessageType::Sensor, wire::read_sensor);
}
[[nodiscard]] inline Decoded<ActuatorCommand> decode_command(const std::vector<std::uint8_t>& bytes) {
    auto d = wire::decode_as<ActuatorCommand>(bytes, MessageType::Command, wire::read_command);
    if (d.ok) {
        const auto ph = static_cast<int>(d.value.phase);
        if (ph < 0 || ph > static_cast<int>(FlightPhase::Landed)) {
            d.ok = false;
            d.error = "unknown flight phase";
        }
    }
    return d;
}

}  // namespace vtvl::interfaces
