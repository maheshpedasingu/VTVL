// flight_software.hpp - the flight computer's top level (FSW-01).
//
// Inputs: a sensor packet and the clock, once per cycle. Outputs: the actuator
// command and a navigation telemetry frame (the estimate, sent down for logging
// only; the simulation never feeds it back into the physics). With realistic
// sensors the navigation filter runs every cycle; with the ideal truth-copying
// sensor (test mode) it does not.
//
// The open-loop program does not use the estimate yet: it needs only time and
// the propellant gauge. Guidance and control (Phase 6) will fly on the estimate.
#pragma once

#include "fsw/navigation.hpp"
#include "fsw/open_loop_hop.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct FswOutput {
    interfaces::ActuatorCommand command;
    interfaces::NavTelemetry nav;
};

class FlightSoftware {
public:
    FlightSoftware(const OpenLoopHopParams& program, const NavConfig& nav) : program_(program), nav_(nav) {}

    [[nodiscard]] FswOutput step(const interfaces::SensorPacket& packet) {
        FswOutput out;
        if (!packet.from_truth) {
            nav_.step(packet);
            out.nav = nav_.telemetry();
        }
        out.command = program_.step(packet);
        return out;
    }

private:
    OpenLoopHop program_;
    Navigator nav_;
};

}  // namespace vtvl::fsw
