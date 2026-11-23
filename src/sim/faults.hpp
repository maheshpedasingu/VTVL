// faults.hpp - configurable fault injection (Phase 8c; directive section 15; M-18).
//
// One fault per scenario, from the optional [fault] table. Faults are injected on
// the WORLD side of the flight-computer boundary (sensor packets, actuators, the
// engine, the command path), except "nav_corruption", which is a flagged test hook
// inside the flight software (it stands for a software or memory fault).
//
//   type                     what happens in [start_s, start_s + duration_s)
//                            (duration_s <= 0: until the end of the run)
//   sensor_dropout           `sensor` (imu, baro, altimeter, gnss) delivers nothing
//   sensor_bias              `sensor` reads off by: gnss `vector` m on position;
//                            baro `magnitude` Pa (+ `rate` Pa/s since start);
//                            altimeter `magnitude` m; imu_accel `vector` m/s^2;
//                            imu_gyro `vector` rad/s
//   sensor_nan               `sensor` (imu, baro, altimeter, gnss, propellant) delivers NaN
//   engine_underperformance  the engine delivers `magnitude` x its thrust per unit of
//                            propellant (effective exhaust velocity scaled)
//   gimbal_stuck             gimbal `axis` (pitch, yaw) frozen where it is at start_s
//   gimbal_slow              gimbal `axis` rate limit x `magnitude`
//   command_delay            commands reach the actuators `magnitude` s late
//   packet_loss              the flight computer receives no sensor packets (it does
//                            not run; the actuators hold the last command)
//   leg_switch_spurious      the leg touchdown switches read closed (latched)
//   leg_switch_open          the leg touchdown switches never close (failed open, Phase 9c)
//   nav_corruption           TEST HOOK: navigation estimate + `vector` m (position),
//                            + `rate_vector` m/s (velocity), once, at start_s
#pragma once

#include <string>

#include "core/vec3.hpp"

namespace vtvl::sim {

enum class FaultType {
    None,
    SensorDropout,
    SensorBias,
    SensorNan,
    EngineUnderperformance,
    GimbalStuck,
    GimbalSlow,
    CommandDelay,
    PacketLoss,
    LegSwitchSpurious,
    NavCorruption,
    LegSwitchOpen,
};

struct FaultSpec {
    FaultType type{FaultType::None};
    std::string type_name;  // as written in the scenario
    std::string sensor;
    std::string axis;
    double start_s{0.0};
    double duration_s{0.0};  // <= 0: permanent
    double magnitude{0.0};
    double rate{0.0};
    core::Vec3 vector{};
    core::Vec3 rate_vector{};

    [[nodiscard]] bool active(double t) const {
        return type != FaultType::None && t >= start_s - 1e-9 && (duration_s <= 0.0 || t < start_s + duration_s - 1e-9);
    }
    [[nodiscard]] double end_s() const { return duration_s > 0.0 ? start_s + duration_s : -1.0; }
};

}  // namespace vtvl::sim
