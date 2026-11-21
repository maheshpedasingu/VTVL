// packets.hpp - the ONLY data that crosses the flight-computer boundary
// (Architecture interfaces IF-05 and IF-06; requirement FSW-01).
//
//   physical world --(SensorPacket)-->  flight software
//   physical world <--(ActuatorCommand)-- flight software
//
// The flight software (src/fsw) may include this header and src/core, nothing
// from src/world, src/sim or src/sensors. Test V-14 enforces that rule.
#pragma once

#include <cstdint>

#include "core/vec3.hpp"

namespace vtvl::interfaces {

// What the flight computer is told at each of its cycles.
struct SensorPacket {
    std::int64_t tick{0};    // simulation tick at which the packet was produced
    double t_s{0.0};         // time of the measurement [s]
    core::Vec3 r_L{};        // position estimate/measurement, local frame [m]
    core::Vec3 v_L{};        // velocity, local frame [m/s]
    double propellant_kg{0.0};  // usable propellant remaining [kg]
    bool valid{false};
    // True only for the ideal test-mode sensor, which copies ground truth
    // (requirement FSW-02). Realistic sensors (Phase 5) set this false.
    bool from_truth{false};
};

// Flight phases reported by the flight software (for telemetry only).
enum class FlightPhase : int { PadHold = 0, Burn = 1, Coast = 2 };

// What the flight computer asks the actuators to do.
struct ActuatorCommand {
    double throttle{0.0};  // 0 = engine off; otherwise in [throttle_min, throttle_max]
    // 3-DOF only: thrust direction commanded directly as a unit vector in L,
    // because a point mass has no attitude. Phase 4 replaces this with an
    // attitude + gimbal command.
    core::Vec3 thrust_dir_L{0.0, 0.0, 1.0};
    FlightPhase phase{FlightPhase::PadHold};
};

}  // namespace vtvl::interfaces
