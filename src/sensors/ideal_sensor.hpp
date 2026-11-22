// ideal_sensor.hpp - TEST-MODE sensor that copies ground truth into a packet.
//
// There are no realistic sensors yet (those arrive in Phase 5). Rather than
// let the flight software read the simulation state directly, it still goes
// through a SensorPacket, but the packet is marked `from_truth = true`, and the
// simulation refuses to run with this sensor unless the scenario sets
// `truth_access = true`. That flag is written into every telemetry header, so
// no result produced this way can be mistaken for sensor-based flight
// (requirement FSW-02; directive section 9).
#pragma once

#include <cstdint>

#include "interfaces/packets.hpp"
#include "world/rigid_body.hpp"

namespace vtvl::sensors {

[[nodiscard]] inline interfaces::SensorPacket measure_ideal(std::int64_t tick, double t_s,
                                                            const world::VehicleState& truth,
                                                            double usable_propellant_kg,
                                                            const core::Vec3& specific_force_B = {}) {
    interfaces::SensorPacket p;
    p.tick = tick;
    p.t_s = t_s;
    p.r_L = truth.r_L;
    p.v_L = truth.v_L;
    p.q_LB = truth.q_LB;
    p.w_B = truth.w_B;
    p.specific_force_B = specific_force_B;
    p.propellant_kg = usable_propellant_kg;
    p.valid = true;
    p.from_truth = true;
    return p;
}

}  // namespace vtvl::sensors
