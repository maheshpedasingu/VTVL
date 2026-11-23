// scenario.hpp - everything one simulation run needs, loaded and validated
// from a scenario file plus the vehicle file it names (requirements SIM-02, MIS-02).
#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "fsw/flight_software.hpp"
#include "fsw/navigation.hpp"
#include "fsw/open_loop_hop.hpp"
#include "sensors/sensor_suite.hpp"
#include "sim/faults.hpp"
#include "world/aero.hpp"
#include "world/atmosphere.hpp"
#include "world/engine.hpp"
#include "world/gravity.hpp"
#include "world/mass_properties.hpp"
#include "world/rigid_body.hpp"

namespace vtvl::sim {

struct VehicleParams {
    std::string name;
    double dry_mass_kg{0.0};             // structure + engine + legs + RCS gas (sum of mass_model.fixed)
    double propellant_capacity_kg{0.0};  // total propellant the tanks hold
    double propellant_residual_kg{0.0};  // unusable: the engine flames out when only this is left
    world::EngineParams engine;
    world::AeroParams aero;  // C_A(Mach) table, C_Na, centre of pressure, reference area
    world::MassModel mass_model;
    world::RcsParams rcs;
    world::LegParams legs;  // [legs] (Phase 7a, M-15)
    // Leg touchdown switches ([leg_switches], Phase 7b): close once a leg is compressed
    // past the threshold; the flight software sees them after the delay.
    double leg_switch_threshold_m{0.0};
    double leg_switch_delay_s{0.0};
    // Touchdown limits ([touchdown_limits], LND-01; PROPOSED values, P7-03).
    double td_max_vertical_speed_m_s{0.0};
    double td_max_horizontal_speed_m_s{0.0};
    double td_max_tilt_rad{0.0};
    double td_max_rate_rad_s{0.0};
    // Sensor specifications. period_ticks and delay_ticks are filled in by
    // load_scenario from the rates and delays below, once tick_us is known.
    sensors::SensorParams sensors;
    fsw::NavConfig navigation;  // the filter's assumptions (flight software)
    // Attitude controller gains and the flight software's mass-property table
    // ([control]); the period, gimbal and RCS entries are filled in by load_scenario.
    fsw::AttitudeControlConfig control;
    double imu_rate_hz{0.0}, imu_delay_s{0.0};
    double baro_rate_hz{0.0}, baro_delay_s{0.0};
    double altimeter_rate_hz{0.0}, altimeter_delay_s{0.0};
    double gnss_rate_hz{0.0}, gnss_delay_s{0.0};
};

enum class SensorMode { Ideal, Realistic };

struct Scenario {
    std::string name;
    std::filesystem::path scenario_path;
    std::filesystem::path vehicle_path;
    std::uint64_t scenario_hash{0};  // FNV-1a 64 of the scenario file bytes
    std::uint64_t vehicle_hash{0};   // FNV-1a 64 of the vehicle file bytes
    // Software in the loop (Phase 9b): when set, the flight software runs as this
    // program (vtvl_fsw), started with scenario_path; not a file key, set by the
    // runner (vtvl_sim --fsw-process). fsw_deadline_s: wall-clock command deadline
    // (FM-08). fsw_process_args: extra arguments (test hooks of vtvl_fsw).
    std::filesystem::path fsw_process;
    std::vector<std::string> fsw_process_args;
    double fsw_deadline_s{2.0};
    std::int64_t seed{0};            // no randomness yet; recorded for the future

    // [simulation]
    std::int64_t tick_us{1000};
    double max_time_s{0.0};
    std::int64_t fsw_period_ticks{10};
    std::int64_t telemetry_period_ticks{20};
    double event_time_tolerance_s{1e-9};
    bool truth_access{false};
    // Phase 7a: true = the legs meet the ground and the run continues until the
    // vehicle has settled ("landed") or tipped over; false = the first foot
    // reaching the ground ends the run ("ground_contact").
    bool landing_contact{false};
    // [wind] (Phase 8a, M-17): optional; absent means still air.
    world::WindParams wind{};

    // [sensors]
    SensorMode sensor_mode{SensorMode::Ideal};

    // [environment]
    world::GravityParams gravity;
    world::AtmosphereParams atmosphere;

    // [engine_model]
    world::EngineDynamics engine_dynamics{world::EngineDynamics::FirstOrder};

    // [initial_state]
    world::VehicleState initial;  // initial.m_kg = dry mass + initial propellant
    double initial_propellant_kg{0.0};
    bool initial_on_pad{false};

    VehicleParams vehicle;
    fsw::OpenLoopHopParams program;
    fsw::ProgramType program_type{fsw::ProgramType::OpenLoopHop};
    fsw::AttitudeStepParams attitude_step{};
    fsw::GuidanceConfig guidance{};  // guided_hop only (mission values + vehicle design data)
    // Phase 8c: the flight software's fault monitor ([fault_monitor], on by default for
    // guided hops) and the injected fault ([fault], optional).
    fsw::FaultMonitorConfig monitor{};
    FaultSpec fault{};
    // Phase 9c (FM-11): [flight_software] test_mode, the flight software accepts test
    // commands (fault injection inside it, e.g. nav_corruption). Default off.
    bool fsw_test_mode{false};

    [[nodiscard]] fsw::FlightSoftwareOptions fsw_options() const {
        fsw::FlightSoftwareOptions o{program_type, attitude_step, vehicle.control, guidance};
        o.monitor = monitor;
        o.test_mode = fsw_test_mode;
        o.gnss_sigma_h_m = vehicle.navigation.gnss_horizontal_sigma_m;
        o.gnss_sigma_v_m = vehicle.navigation.gnss_vertical_sigma_m;
        o.gnss_sigma_vel_m_s = vehicle.navigation.gnss_velocity_sigma_m_s;
        return o;
    }
};

// Loads and validates. Throws ConfigError (from toml_subset.hpp) with the file,
// line and key on any problem, including keys the loader does not recognise.
[[nodiscard]] Scenario load_scenario(const std::filesystem::path& scenario_file);

// FNV-1a 64-bit hash: identifies a file version in telemetry. Not cryptographic.
[[nodiscard]] std::uint64_t fnv1a64(const std::string& bytes);

}  // namespace vtvl::sim
