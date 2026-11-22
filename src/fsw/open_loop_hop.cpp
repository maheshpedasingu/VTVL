#include "fsw/open_loop_hop.hpp"

#include <algorithm>

namespace vtvl::fsw {

interfaces::ActuatorCommand OpenLoopHop::step(const interfaces::SensorPacket& packet) {
    using interfaces::FlightPhase;
    if (!packet.valid) {
        // No trustworthy data: keep the current phase but never ignite blind.
        interfaces::ActuatorCommand hold;
        hold.phase = phase_;
        hold.throttle = (phase_ == FlightPhase::Burn) ? p_.throttle : 0.0;
        return hold;
    }
    if (phase_ == FlightPhase::PadHold && packet.t_s >= p_.ignition_time_s) {
        phase_ = FlightPhase::Burn;
    }
    if (phase_ == FlightPhase::Burn &&
        (packet.t_s >= p_.ignition_time_s + p_.burn_duration_s || packet.propellant_kg <= 0.0)) {
        phase_ = FlightPhase::Coast;
    }
    interfaces::ActuatorCommand cmd;
    cmd.phase = phase_;
    cmd.throttle = (phase_ == FlightPhase::Burn) ? p_.throttle : 0.0;
    double target_p = 0.0;
    double target_y = 0.0;
    if (phase_ == FlightPhase::Burn && packet.t_s >= p_.gimbal_start_s && packet.t_s < p_.gimbal_end_s) {
        target_p = p_.gimbal_pitch_rad;
        target_y = p_.gimbal_yaw_rad;
    }
    // Ramp toward the target by at most one cycle's worth of the gimbal rate
    // limit, so the command never fails the rate check (FSW-03).
    const auto ramp = [this](double from, double to) {
        return from + std::clamp(to - from, -p_.gimbal_step_per_cycle_rad, p_.gimbal_step_per_cycle_rad);
    };
    gimbal_p_ = ramp(gimbal_p_, target_p);
    gimbal_y_ = ramp(gimbal_y_, target_y);
    cmd.gimbal_pitch_rad = gimbal_p_;
    cmd.gimbal_yaw_rad = gimbal_y_;
    if (packet.t_s >= p_.gimbal_start_s && packet.t_s < p_.gimbal_end_s) {
        cmd.rcs_roll_on_time_s = p_.rcs_on_time_s;
    }
    return cmd;
}

}  // namespace vtvl::fsw
