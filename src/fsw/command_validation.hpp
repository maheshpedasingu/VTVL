// command_validation.hpp - last check on every command before it reaches the
// actuators (requirements FSW-03; verification case V-16).
//
// A command is rejected if any value is non-finite, out of range, or changes
// faster than the actuator can follow:
//   throttle            exactly 0 (off) or within [throttle_min, throttle_max]
//   gimbal angle        |delta| <= gimbal limit, each axis
//   gimbal rate         |delta_k - delta_(k-1)| <= rate limit x flight-software period
//   RCS firing time     |t_on| <= flight-software period
// A rejected command is replaced by the LAST VALID command (decision P6-01): in
// flight, cutting the engine because of one bad command would be catastrophic.
// Before the first valid command, the "last valid" command is engine off,
// gimbal centred, no RCS. Every rejection is counted and logged by the caller.
#pragma once

#include <cmath>
#include <string>

#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct CommandLimits {
    double throttle_min{0.0};
    double throttle_max{1.0};
    double gimbal_limit_rad{0.0};
    double gimbal_rate_limit_rad_s{0.0};
    double fsw_period_s{0.0};
};

struct ValidatedCommand {
    interfaces::ActuatorCommand command;
    bool rejected{false};
    std::string reason;
};

class CommandValidator {
public:
    explicit CommandValidator(const CommandLimits& lim) : lim_(lim) {
        last_valid_.throttle = 0.0;
        last_valid_.gimbal_pitch_rad = 0.0;
        last_valid_.gimbal_yaw_rad = 0.0;
        last_valid_.rcs_roll_on_time_s = 0.0;
    }

    [[nodiscard]] ValidatedCommand validate(const interfaces::ActuatorCommand& in) {
        ValidatedCommand out;
        const char* why = check(in);
        if (why != nullptr) {
            out.rejected = true;
            out.reason = why;
            out.command = last_valid_;
            out.command.phase = in.phase;  // the phase report is information, not an actuator value
            // Link data (Phase 9a): this is the actuator side's answer to command `in`
            // (it holds the last valid values), so it reports in's sequence numbers.
            out.command.seq = in.seq;
            out.command.sensor_seq = in.sensor_seq;
            return out;
        }
        out.command = in;
        last_valid_ = in;
        return out;
    }

    [[nodiscard]] const interfaces::ActuatorCommand& last_valid() const { return last_valid_; }

private:
    [[nodiscard]] const char* check(const interfaces::ActuatorCommand& in) const {
        if (!std::isfinite(in.throttle) || !std::isfinite(in.gimbal_pitch_rad) || !std::isfinite(in.gimbal_yaw_rad) ||
            !std::isfinite(in.rcs_roll_on_time_s)) {
            return "non-finite value";
        }
        if (in.throttle != 0.0 && (in.throttle < lim_.throttle_min || in.throttle > lim_.throttle_max)) {
            return "throttle outside [throttle_min, throttle_max] and not zero";
        }
        if (std::abs(in.gimbal_pitch_rad) > lim_.gimbal_limit_rad || std::abs(in.gimbal_yaw_rad) > lim_.gimbal_limit_rad) {
            return "gimbal angle outside +/- gimbal limit";
        }
        // Rate: a step the actuator cannot complete within one cycle. The 1e-9
        // relative margin absorbs rounding in commands ramped at exactly the limit.
        const double max_step = lim_.gimbal_rate_limit_rad_s * lim_.fsw_period_s * (1.0 + 1e-9);
        if (std::abs(in.gimbal_pitch_rad - last_valid_.gimbal_pitch_rad) > max_step ||
            std::abs(in.gimbal_yaw_rad - last_valid_.gimbal_yaw_rad) > max_step) {
            return "gimbal command changes faster than the gimbal rate limit";
        }
        if (std::abs(in.rcs_roll_on_time_s) > lim_.fsw_period_s * (1.0 + 1e-9)) {
            return "RCS firing time longer than the flight-software period";
        }
        return nullptr;
    }

    CommandLimits lim_;
    interfaces::ActuatorCommand last_valid_;
};

}  // namespace vtvl::fsw
