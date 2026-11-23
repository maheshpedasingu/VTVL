// fsw_wire.hpp - the flight computer's reply message: the actuator command and the
// cycle's telemetry (Phase 9b; requirements FSW-01 as amended by P5-07, FM-04).
//
// The simulator logs the telemetry and never feeds it back into the flight software.
// Fields in declaration order, in the byte format of interfaces/wire.hpp, so a reply
// arrives bit for bit (FM-12). NIS records name their sensor as a small code (the
// struct holds a pointer to a static name).
#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "fsw/flight_software.hpp"
#include "interfaces/wire.hpp"

namespace vtvl::fsw {

namespace detail {

inline constexpr const char* kNisSensors[] = {"baro", "altimeter", "gnss"};

inline void write_reply(interfaces::wire::Writer& w, const FswOutput& o) {
    interfaces::wire::write_payload(w, o.command);
    const auto& n = o.nav;
    w.boolean(n.valid);
    w.f64(n.t_s);
    w.vec3(n.r_L);
    w.vec3(n.v_L);
    w.quat(n.q_LB);
    w.vec3(n.accel_bias_B);
    w.vec3(n.gyro_bias_B);
    w.f64(n.baro_bias_pa);
    w.vec3(n.accel_axial_coupling);
    for (double v : n.P.a) {
        w.f64(v);
    }
    w.u32(static_cast<std::uint32_t>(n.nis.size()));
    for (const auto& r : n.nis) {
        std::uint8_t code = 255;
        for (std::uint8_t i = 0; i < 3; ++i) {
            if (std::strcmp(r.sensor, kNisSensors[i]) == 0) {
                code = i;
            }
        }
        w.u8(code);
        w.f64(r.t_meas_s);
        w.f64(r.nis);
        w.i32(r.dof);
        w.boolean(r.accepted);
        w.f64(r.nis_velocity);
    }
    const auto& c = o.control;
    w.vec3(c.attitude_error_B);
    w.vec3(c.alpha_cmd_B);
    w.vec3(c.moment_cmd_B);
    w.f64(c.thrust_estimate_n);
    w.f64(c.allocation.gimbal_pitch_rad);
    w.f64(c.allocation.gimbal_yaw_rad);
    w.f64(c.allocation.rcs_roll_on_time_s);
    w.f64(c.allocation.magnitude_scale);
    w.f64(c.allocation.rate_scale);
    w.boolean(c.allocation.roll_saturated);
    const auto& s = o.setpoint;
    w.quat(s.q_LB_ref);
    w.vec3(s.w_B_ref);
    w.f64(s.throttle);
    w.boolean(s.engaged);
    w.boolean(s.thrust_expected);
    w.f64(o.predicted_apogee_m);
    w.u32(static_cast<std::uint32_t>(o.events.size()));
    for (const auto& e : o.events) {
        w.str(e);
    }
}

inline FswOutput read_reply(interfaces::wire::Reader& r) {
    FswOutput o;
    o.command = interfaces::wire::read_command(r);
    auto& n = o.nav;
    n.valid = r.boolean();
    n.t_s = r.f64();
    n.r_L = r.vec3();
    n.v_L = r.vec3();
    n.q_LB = r.quat();
    n.accel_bias_B = r.vec3();
    n.gyro_bias_B = r.vec3();
    n.baro_bias_pa = r.f64();
    n.accel_axial_coupling = r.vec3();
    for (double& v : n.P.a) {
        v = r.f64();
    }
    const std::uint32_t k = r.count();
    for (std::uint32_t i = 0; i < k && !r.failed(); ++i) {
        interfaces::NisRecord rec;
        const std::uint8_t code = r.u8();
        if (code > 2) {
            r.fail();
            break;
        }
        rec.sensor = kNisSensors[code];
        rec.t_meas_s = r.f64();
        rec.nis = r.f64();
        rec.dof = r.i32();
        rec.accepted = r.boolean();
        rec.nis_velocity = r.f64();
        n.nis.push_back(rec);
    }
    auto& c = o.control;
    c.attitude_error_B = r.vec3();
    c.alpha_cmd_B = r.vec3();
    c.moment_cmd_B = r.vec3();
    c.thrust_estimate_n = r.f64();
    c.allocation.gimbal_pitch_rad = r.f64();
    c.allocation.gimbal_yaw_rad = r.f64();
    c.allocation.rcs_roll_on_time_s = r.f64();
    c.allocation.magnitude_scale = r.f64();
    c.allocation.rate_scale = r.f64();
    c.allocation.roll_saturated = r.boolean();
    auto& s = o.setpoint;
    s.q_LB_ref = r.quat();
    s.w_B_ref = r.vec3();
    s.throttle = r.f64();
    s.engaged = r.boolean();
    s.thrust_expected = r.boolean();
    o.predicted_apogee_m = r.f64();
    const std::uint32_t m = r.count();
    for (std::uint32_t i = 0; i < m && !r.failed(); ++i) {
        o.events.push_back(r.str());
    }
    return o;
}

}  // namespace detail

[[nodiscard]] inline std::vector<std::uint8_t> encode_reply(const FswOutput& o) {
    return interfaces::wire::frame_with(interfaces::MessageType::Reply,
                                        [&](interfaces::wire::Writer& w) { detail::write_reply(w, o); });
}

[[nodiscard]] inline interfaces::Decoded<FswOutput> decode_reply(const std::vector<std::uint8_t>& bytes) {
    auto d = interfaces::wire::decode_as<FswOutput>(bytes, interfaces::MessageType::Reply, detail::read_reply);
    if (d.ok) {
        const auto ph = static_cast<int>(d.value.command.phase);
        if (ph < 0 || ph > static_cast<int>(interfaces::FlightPhase::Landed)) {
            d.ok = false;
            d.error = "unknown flight phase";
        }
    }
    return d;
}

}  // namespace vtvl::fsw
