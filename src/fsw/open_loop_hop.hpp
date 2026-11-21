// open_loop_hop.hpp - Phase 2 flight program: a timed burn, then coast.
//
// This is deliberately not a guidance law (that is Phase 6). Its job is to
// exercise the flight-computer boundary end to end: it sees only SensorPacket
// and returns only ActuatorCommand. It uses nothing but the packet's time and
// propellant reading.
//
// States: PadHold -> Burn  when t >= ignition_time
//         Burn    -> Coast when t >= ignition_time + burn_duration,
//                           or when reported propellant reaches zero
#pragma once

#include "core/vec3.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct OpenLoopHopParams {
    double ignition_time_s{0.0};
    double burn_duration_s{0.0};
    double throttle{1.0};
    core::Vec3 thrust_dir_L{0.0, 0.0, 1.0};
};

class OpenLoopHop {
public:
    explicit OpenLoopHop(const OpenLoopHopParams& p) : p_(p) {}

    [[nodiscard]] interfaces::ActuatorCommand step(const interfaces::SensorPacket& packet);

    [[nodiscard]] interfaces::FlightPhase phase() const { return phase_; }

private:
    OpenLoopHopParams p_;
    interfaces::FlightPhase phase_{interfaces::FlightPhase::PadHold};
};

}  // namespace vtvl::fsw
