// executive.hpp - the simulation executive: one deterministic loop that owns
// time (requirements NUM-02, NUM-03, NUM-05, SIM-01).
//
// Each tick of length dt = tick_us microseconds:
//   0. sensors sample the truth state (realistic mode) and release delayed data
//   1. if tick % fsw_period == 0: sensor packet -> flight software -> command validation
//      (the command is then held constant until the next flight-software cycle)
//   2. engine sequencer: command -> engine mode and throttle TARGET (start delay,
//      shutdown tail-off); pad constraint decided
//   3. if tick % telemetry_period == 0: record the state at the START of the tick
//   4. advance the physics by dt with RK4, locating events inside the step by
//      bisection to event_time_tolerance_s:
//        flameout       - usable propellant reaches zero; engine off, run continues
//        ground contact - ends the run
// Time is the integer tick count; t = tick * tick_us / 1e6, never accumulated.
#pragma once

#include <cmath>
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

struct SimEvent;

class TelemetrySink {
public:
    virtual ~TelemetrySink() = default;
    virtual void row(const TelemetryRow& r) = 0;
    // Phase 10c: each event as it is recorded (for the live stream). Default: ignored.
    virtual void event(const SimEvent& /*e*/) {}
};

// One navigation frame with its true error (computed here, on the simulation
// side: the flight software never sees the truth). Error state as in
// interfaces::NavTelemetry: dr, dv, dtheta (body), db_a, db_g, db_p.
struct NavRecord {
    interfaces::NavTelemetry nav;
    core::Vector<interfaces::kNavStates> error{};
    double nees{0.0};      // 16 dof
    double nees_pos{0.0};  // 3 dof
    double nees_vel{0.0};  // 3 dof
    double nees_att{0.0};  // 3 dof
};

class NavigationSink {
public:
    virtual ~NavigationSink() = default;
    virtual void record(const NavRecord& r) = 0;
};

struct SimEvent {
    std::string name;
    double t_s{0.0};
};

// Touchdown (Phase 7a, LND-01): the state when the first foot reaches the ground,
// and what happened afterwards. Filled only when the run reaches the ground.
struct TouchdownReport {
    bool occurred{false};
    double t_s{0.0};
    double vertical_speed_m_s{0.0};    // -v_z (positive: descending)
    double horizontal_speed_m_s{0.0};
    double tilt_rad{0.0};
    double body_rate_rad_s{0.0};       // |w|
    core::Vec3 position_L{};           // CoM at touchdown
    core::Vec3 site_L{};               // landing site (the pad, unless the mission names one)
    [[nodiscard]] double miss_distance_m() const {
        return std::hypot(position_L.x - site_L.x, position_L.y - site_L.y);
    }
    double max_compression_m{0.0};     // largest leg compression afterwards (contact runs)
    bool bottomed_out{false};
    std::string outcome;               // "landed", "landed_engine_running" (Phase 9c), "tipped_over", "not_settled", "crashed" (nose first),
                                       // or "" (no contact model)
    bool within_limits{false};         // speeds, tilt, rate within limits, no bottoming, landed
};

struct RunResult {
    std::string termination;  // "ground_contact", "landed", "tipped_over", "crashed" or "max_time"
    double t_end_s{0.0};
    std::int64_t ticks{0};
    world::VehicleState final_state;
    double apogee_m{0.0};
    int rejected_commands{0};
    std::vector<SimEvent> events;
    TouchdownReport touchdown;
};

// Phase 8c: what the run tells about the injected fault (record required by
// directive section 15: initiation, detection time, classification, response,
// outcome). Built from the run's events. A detection before the fault starts (or in
// a run without a fault) is a false alarm, except an engine-underperformance
// detection when the TRUE engine is dispersed below the monitor's threshold: that
// detection is correct and is counted in dispersion_detections (review of
// 2026-11-22). The truth ratio is used for scoring only, never by the flight software.
struct FaultSummary {
    bool injected{false};
    std::string type;
    double start_s{-1.0};
    double end_s{-1.0};           // -1: permanent
    bool detected{false};
    double detection_t_s{-1.0};
    std::string classification;   // first detection after the start: "<class>: <detail>"
    std::vector<std::string> responses;
    int false_alarms{0};
    int dispersion_detections{0};
    [[nodiscard]] double latency_s() const { return detected ? detection_t_s - start_s : -1.0; }
};
// true_engine_ratio: true thrust / design thrust from [truth_dispersion] (1 if none);
// engine_threshold: the monitor's engine_ratio_threshold.
[[nodiscard]] FaultSummary summarize_faults(const FaultSpec& fault, const std::vector<SimEvent>& events,
                                            double true_engine_ratio = 1.0, double engine_threshold = 0.92);
// The same for a loaded scenario: the truth ratio is the true vacuum Isp over the
// design value the monitor was given (thrust is proportional to Isp at a given flow).
[[nodiscard]] inline FaultSummary summarize_faults(const Scenario& sc, const std::vector<SimEvent>& events) {
    const double design = sc.monitor.isp_vacuum_s;
    const double ratio = design > 0.0 ? sc.vehicle.engine.isp_vacuum_s / design : 1.0;
    return summarize_faults(sc.fault, events, ratio, sc.monitor.engine_ratio_threshold);
}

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
// `measurements` and `navigation` may be null (realistic sensors only).
// Throws ConfigError if the scenario asks for something not supported.
[[nodiscard]] RunResult run_simulation(const Scenario& scenario, TelemetrySink* sink,
                                       sensors::MeasurementSink* measurements = nullptr,
                                       NavigationSink* navigation = nullptr);

}  // namespace vtvl::sim
