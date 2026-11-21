// executive.hpp - the simulation executive: one deterministic loop that owns
// time (requirements NUM-02, NUM-03, NUM-05, SIM-01).
//
// Each tick of length dt = tick_us microseconds:
//   0. sensors sample the truth state (realistic mode) and release delayed data
//   1. if tick % fsw_period == 0: sensor packet -> flight software -> command validation
//      (the command is then held constant until the next flight-software cycle)
//   2. engine sequencer: command -> engine mode and throttle TARGET (start delay,
//      shutdown tail-off); pad constraint decided; IMU accumulates this tick's
//      specific force and body rate
//   3. if tick % telemetry_period == 0: record the state at the START of the tick
//   4. advance the physics by dt with RK4, locating events inside the step by
//      bisection to event_time_tolerance_s:
//        flameout       - usable propellant reaches zero; engine off, run continues
//        ground contact - ends the run
// Time is the integer tick count; t = tick * tick_us / 1e6, never accumulated.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "interfaces/packets.hpp"
#include "sim/scenario.hpp"
#include "world/engine.hpp"
#include "world/rigid_body.hpp"

namespace vtvl::sim {

struct TelemetryRow {
    double t_s{0.0};
    std::int64_t tick{0};
    interfaces::FlightPhase phase{interfaces::FlightPhase::PadHold};
    world::VehicleState state;
    double usable_propellant_kg{0.0};
    double throttle_cmd{0.0};
    double throttle_target{0.0};
    double gimbal_pitch_rad{0.0};
    double gimbal_yaw_rad{0.0};
    world::EngineMode engine_mode{world::EngineMode::Off};
    world::ForceReport forces;  // atmosphere, thrust, aero, mass properties, moments at this state
    bool on_pad{false};
    bool final_row{false};
};

class TelemetrySink {
public:
    virtual ~TelemetrySink() = default;
    virtual void row(const TelemetryRow& r) = 0;
};

struct SimEvent {
    std::string name;
    double t_s{0.0};
};

struct RunResult {
    std::string termination;  // "ground_contact" or "max_time"
    double t_end_s{0.0};
    std::int64_t ticks{0};
    world::VehicleState final_state;
    double apogee_m{0.0};
    int rejected_commands{0};
    std::vector<SimEvent> events;
};

class Clock {
public:
    explicit Clock(std::int64_t tick_us) : tick_us_(tick_us) {}
    [[nodiscard]] double dt() const { return static_cast<double>(tick_us_) / 1.0e6; }
    // Exact integer product, then one correctly rounded division: no drift.
    [[nodiscard]] double time(std::int64_t tick) const { return static_cast<double>(tick * tick_us_) / 1.0e6; }

private:
    std::int64_t tick_us_;
};

// Runs the scenario to termination. `sink` may be null (no telemetry);
// `measurements` may be null (no measurement log; realistic sensors only).
// Throws ConfigError if the scenario asks for something not supported.
[[nodiscard]] RunResult run_simulation(const Scenario& scenario, TelemetrySink* sink,
                                       sensors::MeasurementSink* measurements = nullptr);

}  // namespace vtvl::sim
