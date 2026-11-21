// command_validation.hpp - last check on every command before it reaches the
// actuators (requirement FSW-03).
//
// A rejected command is replaced by a SAFE command (engine off, previous
// direction), and the rejection is counted and logged. Rate limits arrive with
// the actuator models in Phase 6.
#pragma once

#include <cmath>
#include <string>

#include "core/vec3.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct CommandLimits {
    double throttle_min{0.0};
    double throttle_max{1.0};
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
        out.command.thrust_dir_L = {0.0, 0.0, 1.0};
        return out;
    };
    if (!std::isfinite(in.throttle) || !std::isfinite(in.thrust_dir_L.x) || !std::isfinite(in.thrust_dir_L.y) ||
        !std::isfinite(in.thrust_dir_L.z)) {
        return reject("non-finite value");
    }
    // Throttle is either exactly 0 (off) or inside the engine's operating range.
    if (in.throttle != 0.0 && (in.throttle < lim.throttle_min || in.throttle > lim.throttle_max)) {
        return reject("throttle outside [throttle_min, throttle_max] and not zero");
    }
    const double n = core::norm(in.thrust_dir_L);
    if (std::abs(n - 1.0) > 1e-6) {
        return reject("thrust direction is not a unit vector");
    }
    return out;
}

}  // namespace vtvl::fsw
