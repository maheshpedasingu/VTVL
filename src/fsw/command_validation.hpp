// command_validation.hpp - last check on every command before it reaches the
// actuators (requirement FSW-03).
//
// A rejected command is replaced by a SAFE command (engine off, gimbal
// centred), and the rejection is counted and logged. Rate limits arrive with
// the actuator models in Phase 6.
#pragma once

#include <cmath>
#include <string>

#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct CommandLimits {
    double throttle_min{0.0};
    double throttle_max{1.0};
    double gimbal_limit_rad{0.0};
};

struct ValidatedCommand {
    interfaces::ActuatorCommand command;
    bool rejected{false};
    std::string reason;
};

[[nodiscard]] inline ValidatedCommand validate_command(const interfaces::ActuatorCommand& in,
                                                       const CommandLimits& lim) {
    ValidatedCommand out;
    out.command = in;
    const auto reject = [&](const char* why) {
        out.rejected = true;
        out.reason = why;
        out.command.throttle = 0.0;  // safe state: engine off
        out.command.gimbal_pitch_rad = 0.0;
        out.command.gimbal_yaw_rad = 0.0;
        return out;
    };
    if (!std::isfinite(in.throttle) || !std::isfinite(in.gimbal_pitch_rad) || !std::isfinite(in.gimbal_yaw_rad)) {
        return reject("non-finite value");
    }
    // Throttle is either exactly 0 (off) or inside the engine's operating range.
    if (in.throttle != 0.0 && (in.throttle < lim.throttle_min || in.throttle > lim.throttle_max)) {
        return reject("throttle outside [throttle_min, throttle_max] and not zero");
    }
    if (std::abs(in.gimbal_pitch_rad) > lim.gimbal_limit_rad || std::abs(in.gimbal_yaw_rad) > lim.gimbal_limit_rad) {
        return reject("gimbal angle outside +/- gimbal limit");
    }
    return out;
}

}  // namespace vtvl::fsw
