// open_loop_hop.hpp - open-loop flight program: a timed burn, then coast.
//
// This is deliberately not a guidance law (that is Phase 6). Its job is to
// exercise the flight-computer boundary end to end: it sees only SensorPacket
// and returns only ActuatorCommand. It uses nothing but the packet's time and
// propellant reading.
//
// States: PadHold -> Burn  when t >= ignition_time
//         Burn    -> Coast when t >= ignition_time + burn_duration,
//                           or when reported propellant reaches zero
// Optional gimbal pulse (Phase 4, to exercise the 6-DOF model): target gimbal
// angles while burning and gimbal_start <= t < gimbal_end; zero otherwise. The
// command ramps toward the target by gimbal_step_per_cycle_rad per cycle
// (rate limit x period), so it always passes the rate check (Phase 6, FSW-03).
#pragma once

#include "core/vec3.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct OpenLoopHopParams {
    double ignition_time_s{0.0};
    double burn_duration_s{0.0};
    double throttle{1.0};
    double gimbal_pitch_rad{0.0};
    double gimbal_yaw_rad{0.0};
    double gimbal_start_s{0.0};
    double gimbal_end_s{0.0};
    double gimbal_step_per_cycle_rad{1.0e9};  // set by the scenario loader
    // Optional RCS test firing: this on-time [s, signed] every cycle inside the
    // gimbal window (no burn needed). Exercises the RCS path end to end.
    double rcs_on_time_s{0.0};
};

class OpenLoopHop {
public:
    explicit OpenLoopHop(const OpenLoopHopParams& p) : p_(p) {}

    [[nodiscard]] interfaces::ActuatorCommand step(const interfaces::SensorPacket& packet);

    [[nodiscard]] interfaces::FlightPhase phase() const { return phase_; }

private:
    OpenLoopHopParams p_;
    interfaces::FlightPhase phase_{interfaces::FlightPhase::PadHold};
    double gimbal_p_{0.0};  // last commanded gimbal angles
    double gimbal_y_{0.0};
};

}  // namespace vtvl::fsw
