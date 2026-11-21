#include "fsw/open_loop_hop.hpp"

namespace vtvl::fsw {

interfaces::ActuatorCommand OpenLoopHop::step(const interfaces::SensorPacket& packet) {
    using interfaces::FlightPhase;
    if (!packet.valid) {
        // No trustworthy data: keep the current phase but never ignite blind.
        interfaces::ActuatorCommand hold;
        hold.phase = phase_;
        hold.throttle = (phase_ == FlightPhase::Burn) ? p_.throttle : 0.0;
        hold.thrust_dir_L = p_.thrust_dir_L;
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
    cmd.thrust_dir_L = p_.thrust_dir_L;
    cmd.throttle = (phase_ == FlightPhase::Burn) ? p_.throttle : 0.0;
    return cmd;
}

}  // namespace vtvl::fsw
